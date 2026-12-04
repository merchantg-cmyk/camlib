//! Turning operations planned as checked XZ motion (x = radius).
//!
//! Every move is checked before it is emitted: the insert (a convex polygon
//! containing the nose) swept along a line is the convex hull of its two end
//! poses, and must not reach into the part; the holder must not reach into
//! the current stock; a rapid must not touch the stock at all. Each cutting
//! move then updates the axisymmetric stock.
//!
//! Finishing follows the arcs of its path (the profile's arcs offset by the
//! nose radius, the nose rolling round a sharp corner) with arc moves, which
//! controllers interpolate natively in G18 (G2/G3; LinuxCNC G-code
//! reference, FANUC and Centroid lathe manuals). An arc move is checked in
//! pieces, each inside the triangle of its two ends and the corner of their
//! tangents: the same hulls, checks and stock steps as the chords it
//! replaces (`arc_steps`).
use super::{
    chucking::{self, ChuckGrip, Piece},
    profile::{Envelope, Seg, TurnProfile},
    stock::{TurnChange, TurnSide, TurnStock, TurnStockSpec},
    tool::{Hand, TurningTool},
};
use crate::{
    motion::{CompensationSide, Coolant, Curve, Event, Motion, MoveKind, Plane, SpindleDirection},
    stock::CancelSignal,
    tool::{Cutter, CutterShape, HolderSection, ToolAssembly},
};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TurnToolSetting {
    pub tool: TurningTool,
    /// T word and offset (wear/geometry) number: T0101 = number 1, offset 1.
    pub number: u32,
    pub offset: u32,
    /// The tool's controlled point from the carriage reference, [radius, z]
    /// in the work axes' directions (see `TurnToolChange`). Declared by the
    /// caller; read only by the tool-change modes that need it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub carriage_to_tip_mm: Option<[f64; 2]>,
}

/// Where a lathe tool change leaves the new tool's controlled point (#416).
///
/// The carriage (cross slide and tool post, or turret) carries one reference
/// point R; a mounted tool's controlled point is at R + its
/// `carriage_to_tip_mm`, a vector fixed by how the tool is held. A tool
/// change replaces that vector; what the machine does with R meanwhile is
/// the mode:
///
/// - `TipKept`: the new controlled point is where every tool starts, the
///   setup's start position (a turret whose tool change brings each tool to
///   one programmed point). No offset is read.
/// - `CarriageKept`: no axis moves (the T word only applies the new offset;
///   a quick-change tool post, the holder swapped by hand). R stays, so
///   new point = old point - old `carriage_to_tip_mm` + new `carriage_to_tip_mm`.
/// - `MachinePosition`: the change brings R to `position_mm`, so
///   new point = `position_mm` + new `carriage_to_tip_mm`.
/// - `CarriageKeptWithin` (#421): no axis moves, as with `CarriageKept`, but
///   the tools' offsets are known only to the control. What is declared is a
///   bound for the tool post: no tool's controlled point is more than
///   `tip_within_mm` ([radius, z]) from where any other tool's is. After the
///   T word the new point is somewhere in the box `old point ± tip_within_mm`
///   and nothing more is known; the program's next block is a rapid of that
///   point to the start position (the regroup), after which the position is
///   exact again. No `carriage_to_tip_mm` is read. The planner and the replay
///   of a posted program check the new tool over the whole box (see
///   `regroup_region`); the moves themselves start every tool at the start
///   position, as with `TipKept`.
///
/// camlib never assumes an offset or a bound: a mode that reads one refuses
/// a setup without it, by name.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case", try_from = "ToolChangeWire")]
pub enum TurnToolChange {
    #[default]
    TipKept,
    CarriageKept,
    MachinePosition {
        /// The carriage reference at the change, [radius, z], in the frame
        /// each `carriage_to_tip_mm` leads from to work coordinates.
        position_mm: [f64; 2],
    },
    CarriageKeptWithin {
        /// How far any tool's controlled point can be from any other's on
        /// this tool post, [radius, z], each a distance (not negative).
        tip_within_mm: [f64; 2],
    },
}

/// A `TurnToolChange` as it is written: read whole, so that a mode with a
/// value that is not its own is refused instead of read as the mode without
/// it (a `carriage_kept` carrying a `tip_within_mm` is not the exact form).
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ToolChangeWire {
    mode: String,
    #[serde(default)]
    position_mm: Option<[f64; 2]>,
    #[serde(default)]
    tip_within_mm: Option<[f64; 2]>,
}

impl TryFrom<ToolChangeWire> for TurnToolChange {
    type Error = String;
    fn try_from(wire: ToolChangeWire) -> Result<Self, String> {
        match (wire.mode.as_str(), wire.position_mm, wire.tip_within_mm) {
            ("tip_kept", None, None) => Ok(Self::TipKept),
            ("carriage_kept", None, None) => Ok(Self::CarriageKept),
            ("machine_position", Some(position_mm), None) => {
                Ok(Self::MachinePosition { position_mm })
            }
            ("carriage_kept_within", None, Some(tip_within_mm)) => {
                Ok(Self::CarriageKeptWithin { tip_within_mm })
            }
            (mode, ..) => Err(format!(
                "a lathe tool change is tip_kept, carriage_kept, machine_position with its position_mm (and nothing else), or carriage_kept_within with its tip_within_mm (and nothing else), not {mode:?} with these values: no value is assumed and none is ignored"
            )),
        }
    }
}

/// Where a new tool's controlled point can be between the T word of a
/// `CarriageKeptWithin` change and the end of its regroup rapid (#421): the
/// corners ([radius, z]) of the axis-aligned rectangle that holds the box
/// `old ± bound` and the regroup's target `to`.
///
/// Why this rectangle holds every case. `old` is where the tool before
/// stopped; the T word moves no axis, so the new tool's point p is in the
/// box B = `old ± bound` (the declared bound, nothing else is known). That
/// is the state at the swap, before any move. The regroup is one rapid from
/// p to `to` that moves both axes. Only the lathe posts' own premise for a
/// rapid is used (examples/centroid_lathe_post.py, fanuc_lathe_post.py: G0
/// runs each axis at its own rate, which keeps the tool inside the rectangle
/// of the two moves; the path inside it is not known, which is why they
/// refuse every other two-axis rapid): the whole path lies in the rectangle
/// spanned by p and `to`, which lies in the rectangle spanned by B and `to`.
/// So the point is in this rectangle Q from the T word until the regroup
/// ends: the swap and the move are one region, checked once.
///
/// The tool is rigid about its controlled point, so the tool over all of Q
/// is the union of piece + q for q in Q and every convex piece of the insert
/// and the holder. For a convex piece, piece + Q is convex and is the hull of
/// the piece at Q's four corners (conv(P + {c_i}) = P + conv{c_i} = P + Q):
/// exactly what the move kernel checks when its step's points are the four
/// corners. An obstacle met only from the middle of an edge or from the
/// interior of Q is inside that hull, not only those met at a corner.
pub(crate) fn regroup_region(old: [f64; 2], bound: [f64; 2], to: [f64; 2]) -> [[f64; 2]; 4] {
    let lo = [
        (old[0] - bound[0]).min(to[0]),
        (old[1] - bound[1]).min(to[1]),
    ];
    let hi = [
        (old[0] + bound[0]).max(to[0]),
        (old[1] + bound[1]).max(to[1]),
    ];
    [lo, [hi[0], lo[1]], hi, [lo[0], hi[1]]]
}

impl TurnToolChange {
    pub fn is_tip_kept(&self) -> bool {
        *self == Self::TipKept
    }

    fn name(&self) -> &'static str {
        match self {
            Self::TipKept => "tip_kept",
            Self::CarriageKept => "carriage_kept",
            Self::MachinePosition { .. } => "machine_position",
            Self::CarriageKeptWithin { .. } => "carriage_kept",
        }
    }

    /// The modes that move the controlled point by the tools' declared
    /// offsets (a new tool then starts only where its change leaves it).
    /// `TipKept` and `CarriageKeptWithin` start every tool at the start
    /// position.
    pub fn places_by_offset(&self) -> bool {
        matches!(self, Self::CarriageKept | Self::MachinePosition { .. })
    }

    /// The declared bound of a `CarriageKeptWithin` change.
    pub fn tip_within(&self) -> Option<[f64; 2]> {
        match self {
            Self::CarriageKeptWithin { tip_within_mm } => Some(*tip_within_mm),
            _ => None,
        }
    }

    /// `tool`'s declared offset, or a refusal naming the tool.
    fn offset(&self, tools: &[TurnToolSetting], tool: &str) -> Result<[f64; 2], String> {
        let setting = tools
            .iter()
            .find(|t| t.tool.id == tool)
            .ok_or_else(|| format!("tool change to an undeclared tool {tool:?}"))?;
        let offset = setting.carriage_to_tip_mm.ok_or_else(|| {
            format!(
                "tool {tool:?} has no carriage_to_tip_mm: a {} tool change places each tool by its offset from the carriage reference (radius, z), and camlib assumes none; declare TurnToolSetting(carriage_to_tip_mm=...) for it",
                self.name()
            )
        })?;
        if !offset.iter().all(|v| v.is_finite() && v.abs() <= 1e6) {
            return Err(format!(
                "tool {tool:?}: carriage_to_tip_mm {offset:?} must be finite (radius, z) values"
            ));
        }
        Ok(offset)
    }

    /// The setup's declaration is complete: every tool an operation uses has
    /// the offset its mode reads, and a stated position is finite.
    pub fn validate(
        &self,
        tools: &[TurnToolSetting],
        operations: &[TurnOperation],
    ) -> Result<(), String> {
        if let Self::MachinePosition { position_mm } = self
            && !position_mm.iter().all(|v| v.is_finite() && v.abs() <= 1e6)
        {
            return Err(format!(
                "the machine_position tool change needs a finite position_mm (radius, z), not {position_mm:?}"
            ));
        }
        if let Self::CarriageKeptWithin { tip_within_mm } = self {
            if !tip_within_mm
                .iter()
                .all(|v| v.is_finite() && (0. ..=1e6).contains(v))
            {
                return Err(format!(
                    "the carriage_kept tool change's tip_within_mm must be two finite distances in millimetres, not negative (radius, z): how far any tool's tip can be from any other's on the tool post, not {tip_within_mm:?}"
                ));
            }
            // No offset is read. Offsets that are declared all the same must
            // not contradict the bound: it would then be false for these tools.
            let used: Vec<(&str, [f64; 2])> = tools
                .iter()
                .filter(|t| operations.iter().any(|op| op.tool() == t.tool.id))
                .filter_map(|t| Some((t.tool.id.as_str(), t.carriage_to_tip_mm?)))
                .collect();
            for (i, (a, oa)) in used.iter().enumerate() {
                for (b, ob) in &used[i + 1..] {
                    let apart = [(oa[0] - ob[0]).abs(), (oa[1] - ob[1]).abs()];
                    // (A value that is not a number is refused too.)
                    if !(apart[0] <= tip_within_mm[0] && apart[1] <= tip_within_mm[1]) {
                        return Err(format!(
                            "tools {a:?} and {b:?}: their declared carriage_to_tip_mm are radius {}, z {} mm apart, more than the tool change's stated bound tip_within_mm (radius {}, z {}): the bound does not hold for these tools; state a bound that covers every tool on the tool post, or correct the offsets",
                            apart[0], apart[1], tip_within_mm[0], tip_within_mm[1]
                        ));
                    }
                }
            }
            return Ok(());
        }
        if !self.is_tip_kept() {
            for op in operations {
                self.offset(tools, op.tool())?;
            }
        }
        Ok(())
    }

    /// The controlled point of `tool` ([radius, z]) after a change to it.
    /// `position`: the controlled point of the tool mounted before, exactly
    /// where its last move ended; `previous`: that tool (None: the run's
    /// first tool, which `CarriageKept` leaves at `position`, the start).
    /// Planner, stream receiver and replay all use this one expression, so
    /// they agree exactly.
    pub fn tip_after(
        &self,
        tools: &[TurnToolSetting],
        initial: [f64; 2],
        tool: &str,
        position: [f64; 2],
        previous: Option<&str>,
    ) -> Result<[f64; 2], String> {
        match self {
            // With a stated bound (#421) the change is the T word and its
            // regroup rapid to the start position: after it the new point is
            // the start, as with the tip kept.
            Self::TipKept | Self::CarriageKeptWithin { .. } => {
                if !tools.iter().any(|t| t.tool.id == tool) {
                    return Err("tool change to an undeclared tool".into());
                }
                Ok(initial)
            }
            Self::CarriageKept => {
                let new = self.offset(tools, tool)?;
                let Some(previous) = previous else {
                    return Ok(position);
                };
                let old = self.offset(tools, previous)?;
                Ok([position[0] - old[0] + new[0], position[1] - old[1] + new[1]])
            }
            Self::MachinePosition { position_mm } => {
                let new = self.offset(tools, tool)?;
                Ok([position_mm[0] + new[0], position_mm[1] + new[1]])
            }
        }
    }

    /// Where the planner puts `tool` away before a change, and leaves the
    /// last tool: the start position; with `MachinePosition` the tool's own
    /// change position, so the carriage is already where the change wants
    /// it and the change itself moves nothing unchecked.
    pub fn park(
        &self,
        tools: &[TurnToolSetting],
        initial: [f64; 2],
        tool: &str,
    ) -> Result<[f64; 2], String> {
        match self {
            Self::TipKept | Self::CarriageKept | Self::CarriageKeptWithin { .. } => Ok(initial),
            Self::MachinePosition { .. } => self.tip_after(tools, initial, tool, initial, None),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum TurnOperation {
    /// Face the stock's end down to `z_mm` in passes of `stepdown_mm`, the
    /// nose cutting from outside the stock across the axis.
    Face {
        id: String,
        tool: String,
        z_mm: f64,
        stepdown_mm: f64,
        feed_mm_rev: f64,
        rpm: f64,
        /// Constant surface speed (G96, m/min) instead of a fixed rpm; `rpm`
        /// is then the spindle limit (G50). Needs feed per revolution.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        surface_speed_m_min: Option<f64>,
    },
    /// Outside roughing in axial passes (G71 type I): each pass at a radius
    /// `depth_of_cut_mm` below the last, from beyond the stock end toward the
    /// chuck until the part (plus `allowance_mm`) is reached, then retract.
    /// Behind a front larger than what follows (#450, type II), a pass goes
    /// on at feed along the profile over the front and down to its level,
    /// then along it, where the insert can follow the front down (where
    /// not, a wall facing the chuck among others, the pass stops at the
    /// front and what lies behind is left).
    Rough {
        id: String,
        tool: String,
        depth_of_cut_mm: f64,
        allowance_mm: f64,
        feed_mm_rev: f64,
        rpm: f64,
        /// Constant surface speed (G96, m/min) instead of a fixed rpm; `rpm`
        /// is then the spindle limit (G50). Needs feed per revolution.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        surface_speed_m_min: Option<f64>,
        #[serde(default = "retract")]
        retract_mm: f64,
        /// The stretch of the profile this operation turns (#418): its
        /// nose centre works from `z_from_mm` (default: from in front of
        /// the stock) to `z_to_mm` (default: the clearance in front of the
        /// chuck). The rest of the profile is left for another operation
        /// or chucking and reported as such.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        z_from_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        z_to_mm: Option<f64>,
    },
    /// Grooving with a grooving insert: plunges across the groove from
    /// `z_from_mm` to `z_to_mm` (its two side walls) down to
    /// `bottom_radius_mm`, overlapping by `overlap_mm`, each in pecks of
    /// `peck_mm` (if set) with a retract of half a peck after each.
    Groove {
        id: String,
        tool: String,
        z_from_mm: f64,
        z_to_mm: f64,
        bottom_radius_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        peck_mm: Option<f64>,
        #[serde(default = "overlap")]
        overlap_mm: f64,
        feed_mm_rev: f64,
        rpm: f64,
        /// Constant surface speed (G96, m/min) instead of a fixed rpm; `rpm`
        /// is then the spindle limit (G50). Needs feed per revolution.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        surface_speed_m_min: Option<f64>,
    },
    /// Parting off with a grooving insert: its +z side at `z_mm` (the part's
    /// back face), plunged to the axis.
    PartOff {
        id: String,
        tool: String,
        z_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        peck_mm: Option<f64>,
        feed_mm_rev: f64,
        rpm: f64,
        /// Constant surface speed (G96, m/min) instead of a fixed rpm; `rpm`
        /// is then the spindle limit (G50). Needs feed per revolution.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        surface_speed_m_min: Option<f64>,
    },
    /// Outside single-point threading: `passes` spindle-synchronized passes
    /// (constant chip area: depth x sqrt(k / n)) from `z_start_mm` (plus two
    /// leads of run-up) to `z_end_mm`, the insert tip down to the root at
    /// `major_radius_mm - depth_mm`, infeeding along `infeed_angle_deg` (0
    /// radial, 29.5 modified flank; at most the flank, half the insert's
    /// profile angle, #490), then `spring_passes` at full depth.
    Thread {
        id: String,
        tool: String,
        z_start_mm: f64,
        z_end_mm: f64,
        major_radius_mm: f64,
        pitch_mm: f64,
        depth_mm: f64,
        passes: u32,
        #[serde(default)]
        infeed_angle_deg: f64,
        #[serde(default)]
        spring_passes: u32,
        rpm: f64,
        /// Constant surface speed (G96, m/min) instead of a fixed rpm; `rpm`
        /// is then the spindle limit (G50). Needs feed per revolution.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        surface_speed_m_min: Option<f64>,
    },
    /// Inside roughing of the part's bore with a boring tool: axial passes
    /// opening the existing hole by `depth_of_cut_mm`, each from the front
    /// to where the bore (less `allowance_mm`) is reached or `z_end_mm`.
    BoreRough {
        id: String,
        tool: String,
        depth_of_cut_mm: f64,
        allowance_mm: f64,
        z_end_mm: f64,
        feed_mm_rev: f64,
        rpm: f64,
        /// Constant surface speed (G96, m/min) instead of a fixed rpm; `rpm`
        /// is then the spindle limit (G50). Needs feed per revolution.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        surface_speed_m_min: Option<f64>,
        #[serde(default = "retract")]
        retract_mm: f64,
    },
    /// Inside finishing along the part's bore from the front face to
    /// `z_end_mm`, the nose center `nose radius + allowance_mm` inside it.
    BoreFinish {
        id: String,
        tool: String,
        #[serde(default)]
        allowance_mm: f64,
        z_end_mm: f64,
        feed_mm_rev: f64,
        rpm: f64,
        /// Constant surface speed (G96, m/min) instead of a fixed rpm; `rpm`
        /// is then the spindle limit (G50). Needs feed per revolution.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        surface_speed_m_min: Option<f64>,
        /// Tool-nose radius compensation: "computer" (the path is already
        /// the nose's), or "wear" (the same path with G41/G42 on, so the
        /// control applies the wear in its offset's nose radius only).
        #[serde(default)]
        compensation: crate::contour::Compensation,
    },
    /// Face grooving with a face grooving tool: axial plunges across the
    /// declared face groove (TurningJob.face_grooves) between the radii, down
    /// to its bottom, overlapping by `overlap_mm`, in pecks if set.
    FaceGroove {
        id: String,
        tool: String,
        inner_radius_mm: f64,
        outer_radius_mm: f64,
        bottom_z_mm: f64,
        #[serde(default)]
        peck_mm: Option<f64>,
        #[serde(default = "overlap")]
        overlap_mm: f64,
        feed_mm_rev: f64,
        rpm: f64,
        /// Constant surface speed (G96, m/min) instead of a fixed rpm; `rpm`
        /// is then the spindle limit (G50). Needs feed per revolution.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        surface_speed_m_min: Option<f64>,
    },
    /// Drilling on the spindle axis with a drill tool: its tip down to
    /// `depth_z_mm`, in pecks of `peck_mm` (back out of the hole after each,
    /// G83-style) when set.
    Drill {
        id: String,
        tool: String,
        depth_z_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        peck_mm: Option<f64>,
        feed_mm_rev: f64,
        rpm: f64,
        /// Constant surface speed (G96, m/min) instead of a fixed rpm; `rpm`
        /// is then the spindle limit (G50). Needs feed per revolution.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        surface_speed_m_min: Option<f64>,
    },
    /// Outside finishing along the profile (front face first) with the nose
    /// center `nose radius + allowance_mm` outside it.
    Finish {
        id: String,
        tool: String,
        #[serde(default)]
        allowance_mm: f64,
        feed_mm_rev: f64,
        rpm: f64,
        /// Constant surface speed (G96, m/min) instead of a fixed rpm; `rpm`
        /// is then the spindle limit (G50). Needs feed per revolution.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        surface_speed_m_min: Option<f64>,
        /// Tool-nose radius compensation: "computer" (the path is already
        /// the nose's), or "wear" (the same path with G41/G42 on, so the
        /// control applies the wear in its offset's nose radius only).
        #[serde(default)]
        compensation: crate::contour::Compensation,
        /// The stretch of the profile this operation turns (#418), as
        /// `Rough`'s: the path is followed from `z_from_mm` (default: from
        /// the front face) to `z_to_mm` (default: the clearance in front of
        /// the chuck), cut exactly at both.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        z_from_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        z_to_mm: Option<f64>,
    },
}
fn retract() -> f64 {
    0.5
}
fn overlap() -> f64 {
    0.2
}

/// A lathe setup's turning definition (a stream manifest's `turning`): the
/// part, its bore, the chuck, tools and operations. The stock and the start
/// position are the manifest's own.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TurnSetup {
    pub part: TurnProfile,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bore: Option<TurnProfile>,
    pub chuck_z_mm: f64,
    /// The jaws on the work (#418): see `TurningJob::grip`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub grip: Option<ChuckGrip>,
    pub tools: Vec<TurnToolSetting>,
    pub operations: Vec<TurnOperation>,
    pub clearance_mm: f64,
    pub tolerance_mm: f64,
    #[serde(default)]
    pub feed_per_rev: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub face_grooves: Vec<FaceGroove>,
    #[serde(default)]
    pub controlled_point: ControlledPoint,
    /// Where a tool change leaves the new tool (default: the tip kept).
    #[serde(default, skip_serializing_if = "TurnToolChange::is_tip_kept")]
    pub tool_change: TurnToolChange,
}

impl TurnSetup {
    /// The posting stand-ins of the setup's tools (a manifest's `tools`).
    pub fn proxy_tools(&self) -> Vec<ToolAssembly> {
        self.tools.iter().map(|t| proxy(&t.tool)).collect()
    }

    /// The planner input for this setup on `stock` from `initial` ([r, z]).
    pub fn job(&self, id: &str, stock: &TurnStockSpec, initial: [f64; 2]) -> TurningJob {
        TurningJob {
            id: id.into(),
            stock: stock.clone(),
            part: self.part.clone(),
            bore: self.bore.clone(),
            chuck_z_mm: self.chuck_z_mm,
            grip: self.grip,
            tools: self.tools.clone(),
            operations: self.operations.clone(),
            initial_position_mm: initial,
            clearance_mm: self.clearance_mm,
            tolerance_mm: self.tolerance_mm,
            feed_per_rev: self.feed_per_rev,
            face_grooves: self.face_grooves.clone(),
            controlled_point: self.controlled_point,
            tool_change: self.tool_change,
        }
    }

    /// The controlled point ([radius, z]) after a change to `tool`
    /// (`TurnToolChange::tip_after` on this setup's tools).
    pub fn tool_change_tip(
        &self,
        initial: [f64; 2],
        tool: &str,
        position: [f64; 2],
        previous: Option<&str>,
    ) -> Result<[f64; 2], String> {
        self.tool_change
            .tip_after(&self.tools, initial, tool, position, previous)
    }
}

impl TurnOperation {
    pub fn id(&self) -> &str {
        match self {
            Self::Face { id, .. }
            | Self::Rough { id, .. }
            | Self::Groove { id, .. }
            | Self::PartOff { id, .. }
            | Self::Thread { id, .. }
            | Self::Drill { id, .. }
            | Self::FaceGroove { id, .. }
            | Self::BoreRough { id, .. }
            | Self::BoreFinish { id, .. }
            | Self::Finish { id, .. } => id,
        }
    }
    pub fn tool(&self) -> &str {
        match self {
            Self::Face { tool, .. }
            | Self::Rough { tool, .. }
            | Self::Groove { tool, .. }
            | Self::PartOff { tool, .. }
            | Self::Thread { tool, .. }
            | Self::Drill { tool, .. }
            | Self::FaceGroove { tool, .. }
            | Self::BoreRough { tool, .. }
            | Self::BoreFinish { tool, .. }
            | Self::Finish { tool, .. } => tool,
        }
    }
}

/// The turning planner's input: a setup on its stock from its start.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TurningJob {
    pub id: String,
    pub stock: TurnStockSpec,
    pub part: TurnProfile,
    /// The part's bore: the hole's half-section ([radius, z, bulge]) from
    /// the front face to its deepest point (the drill point's tip on the
    /// axis). Drilling and boring stay inside it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bore: Option<TurnProfile>,
    /// The chuck face: no tool part may reach below this z (plus clearance).
    pub chuck_z_mm: f64,
    /// The jaws on the work (#418): how far behind the chuck face they
    /// hold it and on what radius. With it the chuck face may sit along the
    /// part (a second chucking: the part held on a diameter already
    /// turned); the held length is not machined. Without it the part lies
    /// wholly in front of the chuck face.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub grip: Option<ChuckGrip>,
    pub tools: Vec<TurnToolSetting>,
    pub operations: Vec<TurnOperation>,
    /// Start (and tool change) position: [radius, z].
    pub initial_position_mm: [f64; 2],
    #[serde(default = "clearance")]
    pub clearance_mm: f64,
    #[serde(default = "tolerance")]
    pub tolerance_mm: f64,
    /// Post feeds per spindle revolution (G95) instead of per minute.
    #[serde(default)]
    pub feed_per_rev: bool,
    /// Rectangular grooves in the front face (axial, annular): cut with a
    /// face grooving tool (TurnOperation::FaceGroove).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub face_grooves: Vec<FaceGroove>,
    /// The point the program moves: each tool's imaginary tip (where its
    /// offsets are touched off on a diameter and a face) or its nose center.
    #[serde(default)]
    pub controlled_point: ControlledPoint,
    /// Where a tool change leaves the new tool (default: the tip kept).
    #[serde(default, skip_serializing_if = "TurnToolChange::is_tip_kept")]
    pub tool_change: TurnToolChange,
}

/// An annular groove in the part's front face: between `inner_radius_mm`
/// and `outer_radius_mm`, from the face down to `bottom_z_mm`, with square
/// corners (the insert's nose radii stay in its bottom corners).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FaceGroove {
    pub inner_radius_mm: f64,
    pub outer_radius_mm: f64,
    pub bottom_z_mm: f64,
}

/// The point of a turning tool that the program moves (and the start
/// position names).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ControlledPoint {
    /// The imaginary tool tip: the nose center moved one nose radius toward
    /// the diameter (toward the axis outside, away from it inside a bore)
    /// and toward the face the tool cuts toward (-z right hand, +z left
    /// hand; threading inserts: on their center line). Offsets touched off
    /// on a diameter and a face are of this point.
    #[default]
    Tip,
    /// The nose center (offsets of the nose center).
    NoseCenter,
}
fn clearance() -> f64 {
    2.
}
fn tolerance() -> f64 {
    1e-3
}

#[derive(Clone, Debug, Serialize)]
pub struct TurnReport {
    pub id: String,
    pub passes: usize,
    pub moves: usize,
    pub cut_length_mm: f64,
    /// Least clearance of the insert from the part over the operation.
    pub min_part_clearance_mm: f64,
    /// Least clearance of the holder from the stock.
    pub min_holder_clearance_mm: f64,
    /// Caller-declared additional outward slice-hull error, when opted in.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_model_hull_error_mm: Option<f64>,
    /// The z ranges of the part's profile a roughing or finishing operation
    /// did not turn because the jaws hold the work there or its own bounds
    /// end before them (#418): left for another operation or chucking, not
    /// a failure. Ascending; ranges that meet are joined. Reported with a
    /// grip or bounds only.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub left_for_another_setup_z_mm: Vec<[f64; 2]>,
    /// The z ranges of the part's profile, inside the operation's stretch,
    /// that a roughing or finishing operation did not turn because its
    /// insert cannot follow the profile there: a groove, an undercut, a
    /// wall facing the chuck. For roughing, what lies below a front larger
    /// than it that no pass goes over (#447, #450); for finishing, the
    /// profile under a stretch the nose centre bridges at the steepest
    /// angles the insert follows (#458). Left for a sharper insert or a
    /// grooving tool (another chucking would not reach it either), not a
    /// failure. Ascending; ranges that meet are joined.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub left_for_another_tool_z_mm: Vec<[f64; 2]>,
    /// The z ranges of a thread's length (`z_end_mm`..`z_start_mm`) its
    /// deepest pass does not meet the stock in hand (#492): no thread is cut
    /// there (a relief groove it runs out into, a diameter turned below its
    /// root). Ascending; ranges that meet are joined. A thread that meets
    /// no stock at all is refused.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub thread_uncut_z_mm: Vec<[f64; 2]>,
    /// A bore finish whose exit backed off the wall by less than the
    /// setup's clearance (#493): the bar had less room than that in the
    /// bore. Reported only then.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub exit_back_off: Option<ExitBackOff>,
}

/// How far a bore finish's exit backed off the wall (`TurnReport`), when
/// it is less than the clearance asked.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ExitBackOff {
    /// The back-off used toward the axis, mm (radius).
    pub back_off_mm: f64,
    /// The setup's clearance_mm, which the exit backs off by when it fits.
    pub clearance_mm: f64,
    /// Why: the room the bar has in the bore there, the largest back-off
    /// the move checks admit for the exit and the way out (the back-off is
    /// its middle).
    pub room_mm: f64,
    pub reason: String,
}

/// The exact stock change of one move: changed cells (ascending index) and
/// rings it certainly removed inside the material (face grooves).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TurnDelta {
    pub motion_id: u64,
    pub changes: Vec<TurnChange>,
    pub rings: Vec<[f64; 4]>,
}

pub struct TurnPlan {
    /// The program events: work offset, tool changes, spindle, motion.
    pub events: Vec<Event>,
    /// Proxy tool assemblies (posting identity only: the turning geometry
    /// above is what the checks use).
    pub tools: Vec<ToolAssembly>,
    pub reports: Vec<TurnReport>,
    pub stock: TurnStock,
}

/// A milling-style assembly standing in for a turning tool in the program
/// header (id, gauge length for posting); not used for geometry.
fn proxy(t: &TurningTool) -> ToolAssembly {
    let d = (2. * t.nose_radius_mm).max(0.01);
    ToolAssembly {
        id: t.id.clone(),
        cutter: Cutter {
            id: format!("{}-insert", t.id),
            name: "turning insert (posting identity)".into(),
            shape: CutterShape::Flat,
            diameter_mm: d,
            cutting_length_mm: 1.,
            overall_length_mm: 4.,
            shank_diameter_mm: d,
            flutes: 1,
            center_cutting: true,
            material: String::new(),
            neck: None,
        },
        stickout_mm: 2.,
        gauge_length_mm: 3.,
        holders: vec![HolderSection {
            z_min_mm: 2.,
            z_max_mm: 3.,
            radius_min_mm: d / 2.,
            radius_max_mm: d / 2.,
        }],
    }
}

/// The convex hull of `points`, counter-clockwise.
pub(super) fn hull(mut points: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    points.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    points.dedup();
    if points.len() < 3 {
        return points;
    }
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    let mut lower: Vec<[f64; 2]> = vec![];
    for &p in &points {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0. {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper: Vec<[f64; 2]> = vec![];
    for &p in points.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0. {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// The part's bore as the checks compare tools with it (`Envelope::excess`),
/// or None without one. A bore whose deepest point is on the part's back
/// face (within the setup's tolerance: no wall is thinner) goes through the
/// part (#493): past it there is no part, and a boring bar or drill may run
/// out through the back face into the stock that is parted off.
fn bore_envelope(job: &TurningJob) -> Result<Option<Envelope>, String> {
    let tol = job.tolerance_mm;
    job.bore
        .as_ref()
        .map(|b| {
            let envelope = b.envelope(tol / 4.)?;
            Ok(if b.z_range()[0] <= job.part.z_range()[0] + tol {
                envelope.through()
            } else {
                envelope
            })
        })
        .transpose()
}

/// The upper boundary of the stock's possible material as an envelope.
fn stock_envelope(stock: &TurnStock) -> Envelope {
    runs(stock, |c| {
        if c.outer.upper_mm > c.inner.lower_mm {
            c.outer.upper_mm
        } else {
            0.
        }
    })
}

/// The stock's certainly open bore (inner lower bound) over z, for tools
/// working on the axis. Where the stock is gone the bore is unbounded.
fn stock_bore(stock: &TurnStock) -> Envelope {
    runs(stock, |c| {
        if c.outer.upper_mm <= c.inner.lower_mm {
            1e6
        } else {
            c.inner.lower_mm
        }
    })
}

/// A step envelope over the stock's z bins of `radius(cell)`, one flat
/// piece per run of equal radius (points inside a run change no query).
fn runs(stock: &TurnStock, radius: impl Fn(&super::stock::TurnCell) -> f64) -> Envelope {
    let mut points: Vec<[f64; 2]> = vec![];
    let cells = stock.cells();
    let mut i = 0;
    while i < cells.len() {
        let r = radius(&cells[i]);
        let mut j = i;
        while j + 1 < cells.len() && radius(&cells[j + 1]) == r {
            j += 1;
        }
        points.push([stock.bin(i)[0], r]);
        points.push([stock.bin(j)[1], r]);
        i = j + 1;
    }
    Envelope::new(points)
}

struct Planner<'a> {
    job: &'a TurningJob,
    /// Polled before every move: a cancelled plan returns no result.
    cancel: &'a dyn CancelSignal,
    part: Envelope,
    /// The part's bore, if declared (drilling and boring work inside it).
    bore: Option<Envelope>,
    stock: TurnStock,
    events: Vec<Event>,
    /// The stock change of each planned move, in order.
    deltas: Vec<TurnDelta>,
    position: [f64; 2], // (u, v) = (z, r) of the nose center
    /// The controlled point ([radius, z], program coordinates) where the
    /// tool is: where the last emitted move ended, or where a tool change
    /// left the tool (the start position before any). What a receiver of
    /// the moves holds: every emitted move starts exactly here, and a tool
    /// change is measured from here. `position` translated by the tip
    /// offset is the same point up to rounding ((32 + 0.8) - 0.8 is not
    /// 32), which is why the program's point is carried, not recomputed.
    emitted: [f64; 2],
    /// Set by `stand`: the move kernel checks the tool where it stands (a
    /// rapid of no length) and emits nothing.
    standing: bool,
    /// Set by `stand_over` (with `standing`): the nose-center points whose
    /// hull the tool may be anywhere in; the kernel's one step then has
    /// these points instead of a move's two ends. Empty otherwise.
    over: Vec<[f64; 2]>,
    /// Set by `beside_stock` (with `standing`): the kernel's stock test of a
    /// rapid is asked, not enforced. It answers here (true: the insert
    /// would touch the stock) instead of refusing. None otherwise.
    asking: Option<bool>,
    next_id: u64,
    guard: f64,
    /// The last cutting move (from, to), for retracing rapids.
    last_cut: Option<([f64; 2], [f64; 2])>,
    /// Where the last threading pass ended (for its pull-out).
    last_thread: Option<[f64; 2]>,
    /// The spindle: fixed rpm, or constant surface speed (m/min, max rpm).
    spindle: Spin,
}

#[derive(Clone, Copy, PartialEq)]
enum Spin {
    Rpm(f64),
    Css(f64, f64),
}

pub(crate) struct ToolGeom {
    id: String,
    /// Convex pieces of the insert's outline on the centre plane, (u, v)
    /// relative to the nose center: a straight move sweeps each piece into
    /// the hull of its two ends (the cutting face's reach).
    insert: Vec<Vec<[f64; 2]>>,
    /// The insert's and the holder's bodies off the centre plane (#103):
    /// convex 3D pieces (u, v, y), y across the plane; every check uses
    /// their images (projection or radial), the 2D outline only the cut.
    pub(crate) insert_body: Vec<Vec<[f64; 3]>>,
    pub(crate) holder_body: Vec<Vec<[f64; 3]>>,
    /// With a size tolerance (#113), the insert's body at its nominal size
    /// (`insert` and `insert_body` are then the largest insert the
    /// tolerance allows, relative to the measured nose), and the tolerance
    /// (± on d and m, mm): a refusal names the tolerance when the nominal
    /// insert would have cleared.
    pub(crate) nominal_body: Option<(super::body::Pieces3, [f64; 2])>,
    /// A straight grooving blade's flanks (#170): what each is called and
    /// the body's vertices on it, so a refusal names the flank that reaches
    /// the material.
    pub(crate) flanks: Vec<(String, Vec<[f64; 3]>)>,
    rn: f64,
    /// Grooving blade: the trailing corner's nose center this far along z
    /// (signed by hand) from the leading corner's; zero for one nose.
    blade: f64,
    /// A grooving blade (a Groove or FaceGroove insert), told by its kind:
    /// a full-radius blade (width two nose radii) has `blade` zero (#461).
    groove: bool,
    /// A drill on the axis: its radius and point length.
    drill: Option<(f64, f64)>,
    /// Works inside the part's bore (a drill or a boring tool).
    inner: bool,
    /// The controlled point from the nose center, (u, v).
    pub(crate) tip: [f64; 2],
    /// A face grooving blade (pointing -z; `blade` is then the second
    /// corner's offset along r).
    axial: bool,
    /// The insert's non-cutting sides (an outline insert's segments that do
    /// not cut, a grooving blade's top), each with its outward normal; with
    /// a size tolerance, the zones those sides and corners can lie in, each
    /// with the normals its boundary can have there:
    /// material reaching one that leads means the depth of cut exceeds the
    /// cutting edges. With them, the stock removal is the whole region the
    /// insert sweeps.
    back: Option<Vec<super::tool::BackSide>>,
    /// The insert's exact straight sides (relative to the nose center):
    /// what certainly sweeps material. With a size tolerance, the edges at
    /// the nose as far as the least insert's reach, and in `possible` the
    /// largest insert's sides, which may sweep material.
    edges: Vec<[[f64; 2]; 2]>,
    possible: Vec<[[f64; 2]; 2]>,
    /// A solid boring bar (#114): its catalogue minimum bore diameter and
    /// maximum bore depth, premises every move is held to.
    solid_bar: Option<[f64; 2]>,
}

/// How far a flank (its body's vertices, as one piece) reaches into
/// material (None: it has no image to measure).
type FlankMeasure<'a> = dyn Fn(&[Vec<[f64; 3]>]) -> Option<f64> + 'a;

/// The convex pieces of the tool's cutting face that are certainly there,
/// in its frame: what keeps the space it is in, and has swept, clear of
/// stock (`rub.rs`). The insert's outline; with a size tolerance (#113,
/// where the outline is the largest insert), what every insert of the
/// tolerance has: the nose and the two edges at it as far as the least
/// insert's reach (an ISO-form insert is convex, so it contains their
/// hull).
fn cutting_face(tool: &ToolGeom) -> Vec<Vec<[f64; 2]>> {
    if tool.nominal_body.is_none() {
        return tool.insert.clone();
    }
    // The nose's vertices in the outline: within its circumscribed polygon
    // (`tool::circumscribed`: steps of at most 2 degrees).
    let nose = tool.rn / 1f64.to_radians().cos() * (1. + 1e-9) + 1e-12;
    let points = tool
        .insert
        .iter()
        .flatten()
        .copied()
        .filter(|p| p[0].hypot(p[1]) <= nose)
        .chain(tool.edges.iter().flatten().copied())
        .collect();
    vec![hull(points)]
}

/// The polygon mirrored across the spindle axis.
fn mirrored(polygon: &[[f64; 2]]) -> Vec<[f64; 2]> {
    polygon.iter().map(|p| [p[0], -p[1]]).collect()
}
/// How far a face grooving blade (a convex polygon) reaches outside the
/// declared face grooves where it is below the face: its part below the face
/// must lie in one groove (vertical walls, flat bottom), within `tol`.
fn in_face_groove(
    polygon: &[[f64; 2]],
    face: f64,
    grooves: &[FaceGroove],
    tol: f64,
    radial: Option<&[[f64; 2]]>,
) -> f64 {
    // A polygon clipped to u <= face (convex: its vertices bound it).
    let clip = |polygon: &[[f64; 2]]| {
        let n = polygon.len();
        let mut clipped = vec![];
        for i in 0..n {
            let (p, q) = (polygon[i], polygon[(i + 1) % n]);
            if p[0] <= face {
                clipped.push(p);
            }
            if (p[0] - face) * (q[0] - face) < 0. {
                let t = (face - p[0]) / (q[0] - p[0]);
                clipped.push([face, p[1] + t * (q[1] - p[1])]);
            }
        }
        clipped
    };
    // The inner wall and the bottom against `polygon` (the projection: a
    // body point's radius is at least its |v|); the outer wall against the
    // radial image when given (off the centre plane the body reaches out).
    let near = clip(polygon);
    let far = radial.map_or_else(|| near.clone(), clip);
    grooves
        .iter()
        .map(|g| {
            near.iter()
                .map(|p| (g.inner_radius_mm - p[1]).max(g.bottom_z_mm - p[0]))
                .chain(far.iter().map(|p| p[1] - g.outer_radius_mm))
                .fold(f64::NEG_INFINITY, f64::max)
                - tol
        })
        .fold(f64::INFINITY, f64::min)
}

/// How far a tool reaches outside a bore on either side of the axis.
fn outside(bore: &Envelope, polygon: &[[f64; 2]], tol: f64) -> f64 {
    bore.excess(polygon, tol)
        .max(bore.excess(&mirrored(polygon), tol))
}

/// Check a turning tool on its own: its declared values, and with a
/// supplied model (#110) its meshes, placement and insert cross-check (the
/// checks every plan runs before the tool's first move).
pub fn validate_tool(tool: &TurningTool) -> Result<(), String> {
    tool.validate()?;
    if tool.body.as_ref().is_some_and(|b| b.model.is_some()) {
        // The cross-check does not depend on the controlled point.
        tool_geometry(tool, ControlledPoint::NoseCenter)?;
    }
    Ok(())
}

#[cfg(test)]
thread_local! {
    /// How many times this thread built a tool's geometry (#214).
    static GEOMETRY_BUILDS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

pub(crate) fn tool_geometry(
    t: &TurningTool,
    controlled_point: ControlledPoint,
) -> Result<ToolGeom, String> {
    #[cfg(test)]
    GEOMETRY_BUILDS.with(|n| n.set(n.get() + 1));
    let shape = t.shape()?;
    // Tool frame (r, z) to (u, v) = (z, r); a left-hand tool mirrors z,
    // a boring tool (cutting outward, inside a bore) mirrors r.
    let s = if t.hand == Hand::Left { -1. } else { 1. };
    let boring = t.side == TurnSide::Inner;
    let m = if boring { -1. } else { 1. };
    // A face grooving blade: its depth along +z (u), its width along +r.
    let axial = matches!(t.insert, super::tool::Insert::FaceGroove { .. });
    let map = |p: &[f64; 2]| {
        if axial {
            [p[0], p[1]]
        } else {
            [s * p[1], m * p[0]]
        }
    };
    let mapped = |polygon: &[[f64; 2]]| polygon.iter().map(map).collect::<Vec<_>>();
    let body = super::body::body(t)?;
    let (insert_body, holder_body) = (body.insert, body.holder);
    let mapped3 = |pieces: Vec<Vec<[f64; 3]>>| {
        pieces
            .into_iter()
            .map(|piece| {
                piece
                    .into_iter()
                    .map(|p| {
                        let [u, v] = map(&[p[0], p[1]]);
                        [u, v, p[2]]
                    })
                    .collect::<Vec<_>>()
            })
            .collect::<Vec<_>>()
    };
    let (insert_body, mut holder_body) = (mapped3(insert_body), mapped3(holder_body));
    // A supplied model (#110) is the body away from the cut: placed as the
    // tool is mounted (no mirroring), cross-checked against the declared
    // insert, and checked in place of the holder outline's body.
    if let Some(model) = t.body.as_ref().and_then(|b| b.model.as_ref()) {
        let drill = matches!(t.insert, super::tool::Insert::Drill { .. });
        model.check_insert(&t.id, &insert_body, t.nose_radius_mm, drill)?;
        holder_body = model.pieces(&t.id, boring || drill)?;
        if !drill {
            super::model::check_separate_insert(&t.id, &holder_body, boring)?;
        }
    }
    let nominal_body = body
        .nominal_insert
        .zip(t.size_tolerance())
        .map(|(pieces, tolerance)| (mapped3(pieces), [tolerance.d_mm, tolerance.m_mm]));
    let flanks = body
        .flanks
        .into_iter()
        .map(|f| {
            use super::body::BladeFlank;
            // A grooving blade's sides face along z (its reference corner's
            // toward -z, mirrored for a left-hand tool); a face grooving
            // blade's along r (its reference corner's toward the axis).
            let name = match f.flank {
                BladeFlank::Front => "front flank",
                BladeFlank::Corner => "corner flank (between its front and a side)",
                BladeFlank::Side(k) if axial => ["inner side flank", "outer side flank"][k],
                BladeFlank::Side(k) => {
                    if (k == 0) == (s > 0.) {
                        "side flank toward -Z"
                    } else {
                        "side flank toward +Z"
                    }
                }
            };
            let points = mapped3(vec![f.points]).remove(0);
            (
                format!("{name}, {} degrees of clearance", f.clearance_deg),
                points,
            )
        })
        .collect();
    let is_drill = matches!(t.insert, super::tool::Insert::Drill { .. });
    let rn = t.nose_radius_mm;
    let tip = match (controlled_point, &t.insert) {
        (ControlledPoint::NoseCenter, _) | (_, super::tool::Insert::Drill { .. }) => [0., 0.],
        (_, super::tool::Insert::Thread { .. }) => [0., -m * rn],
        // Touched off on the face and the groove's inner diameter.
        (_, super::tool::Insert::FaceGroove { .. }) => [-rn, -rn],
        (_, super::tool::Insert::Outline { .. }) => map(&shape
            .programming_point
            .ok_or("outline insert without a programming point")?),
        _ => [-s * rn, -m * rn],
    };
    let back = shape.back.as_ref().map(|pieces| {
        pieces
            .iter()
            .map(|(piece, normals)| (mapped(piece), mapped(normals)))
            .collect()
    });
    let edges = shape
        .edges
        .iter()
        .map(|e| [map(&e[0]), map(&e[1])])
        .collect();
    let possible = shape
        .possible
        .iter()
        .map(|e| [map(&e[0]), map(&e[1])])
        .collect();
    Ok(ToolGeom {
        id: t.id.clone(),
        back,
        edges,
        possible,
        insert: super::tool::convex_pieces(&mapped(&shape.insert)),
        insert_body,
        holder_body,
        nominal_body,
        flanks,
        solid_bar: t
            .body
            .as_ref()
            .and_then(|b| b.solid_bar.as_ref())
            .map(|h| [h.min_bore_diameter_mm, h.max_bore_depth_mm]),
        tip,
        axial,
        inner: boring || is_drill,
        rn: t.nose_radius_mm,
        blade: match t.insert {
            super::tool::Insert::Groove { width_mm, .. } => s * (width_mm - 2. * t.nose_radius_mm),
            super::tool::Insert::FaceGroove { width_mm, .. } => width_mm - 2. * t.nose_radius_mm,
            _ => 0.,
        },
        groove: matches!(
            t.insert,
            super::tool::Insert::Groove { .. } | super::tool::Insert::FaceGroove { .. }
        ),
        drill: match t.insert {
            super::tool::Insert::Drill {
                diameter_mm,
                point_angle_deg,
                ..
            } => Some((
                diameter_mm / 2.,
                diameter_mm / 2. / (point_angle_deg / 2.).to_radians().tan(),
            )),
            _ => None,
        },
    })
}

/// Where the planner stood (`Planner::mark`), to go back to: everything a
/// move changes.
struct Mark {
    stock: TurnStock,
    events: usize,
    deltas: usize,
    position: [f64; 2],
    emitted: [f64; 2],
    next_id: u64,
    last_cut: Option<([f64; 2], [f64; 2])>,
    last_thread: Option<[f64; 2]>,
}

impl Planner<'_> {
    fn geometry(&self, t: &TurningTool) -> Result<ToolGeom, String> {
        tool_geometry(t, self.job.controlled_point)
    }

    /// Where the planner stands now, for `back_to`.
    fn mark(&self) -> Mark {
        Mark {
            stock: self.stock.clone(),
            events: self.events.len(),
            deltas: self.deltas.len(),
            position: self.position,
            emitted: self.emitted,
            next_id: self.next_id,
            last_cut: self.last_cut,
            last_thread: self.last_thread,
        }
    }

    /// Undo every move planned since `mark`: as if they had never been
    /// planned (nothing leaves the planner before an operation is planned
    /// whole).
    fn back_to(&mut self, mark: Mark) {
        self.stock = mark.stock;
        self.events.truncate(mark.events);
        self.deltas.truncate(mark.deltas);
        self.position = mark.position;
        self.emitted = mark.emitted;
        self.next_id = mark.next_id;
        self.last_cut = mark.last_cut;
        self.last_thread = mark.last_thread;
    }

    /// Check the tool standing where it is, with a rapid's checks (no tool
    /// part behind the chuck face, in the part or touching the stock):
    /// where a tool change placed it, before its first move. A move from
    /// there checks the same pose again as its start; a tool that makes no
    /// move is checked only here. Nothing is emitted.
    fn stand(&mut self, tool: &ToolGeom, op: &str, report: &mut TurnReport) -> Result<(), String> {
        self.standing = true;
        let result = self.travel(tool, op, None, self.position, MoveKind::Rapid, None, report);
        self.standing = false;
        result
    }

    /// Check the tool with its nose center anywhere in the hull of `points`
    /// ((z, r)), with a rapid's checks against the stock as it is: every
    /// convex piece of the insert and the holder swept into the hull of its
    /// poses at `points`, which holds the piece at every point of their hull
    /// (see `regroup_region`). Nothing is emitted and the tool stays where
    /// it is.
    fn stand_over(
        &mut self,
        tool: &ToolGeom,
        op: &str,
        points: &[[f64; 2]],
        report: &mut TurnReport,
    ) -> Result<(), String> {
        self.standing = true;
        self.over = points.to_vec();
        let result = self.travel(tool, op, None, self.position, MoveKind::Rapid, None, report);
        self.standing = false;
        self.over.clear();
        result
    }

    /// Whether the insert, standing with its nose center at `at`, would
    /// touch the stock as it is: the move kernel's own test of a rapid
    /// (same pieces, same guard), asked instead of enforced, so the answer
    /// is exactly whether a rapid from there would be refused for touching
    /// the stock. Nothing is emitted, the tool stays where it is and
    /// `report` is not changed. Anything else the kernel finds about that
    /// pose (the chuck, the part, the holder) is not answered here: the
    /// move that goes there is checked like every move and refuses in its
    /// own words.
    fn beside_stock(
        &mut self,
        tool: &ToolGeom,
        op: &str,
        at: [f64; 2],
        report: &TurnReport,
    ) -> bool {
        let mut unchanged = report.clone();
        self.asking = Some(false);
        let _ = self.stand_over(tool, op, &[at], &mut unchanged);
        self.asking.take() == Some(true)
    }

    /// The check of a `CarriageKeptWithin` tool change (#421): `tool`
    /// everywhere it can be from its T word to the end of its regroup rapid,
    /// with `old` the controlled point where the tool before it (`previous`)
    /// stopped and `to` the regroup's target, both [radius, z]. A refusal
    /// names the change, the bound, the start position and what would fix it.
    #[allow(clippy::too_many_arguments)]
    fn regroup(
        &mut self,
        tool: &ToolGeom,
        op: &str,
        previous: &str,
        old: [f64; 2],
        bound: [f64; 2],
        to: [f64; 2],
        report: &mut TurnReport,
    ) -> Result<(), String> {
        // The region in the kernel's frame: (z, r) of the nose center.
        let corners =
            regroup_region(old, bound, to).map(|c| [c[1] - tool.tip[0], c[0] - tool.tip[1]]);
        self.stand_over(tool, op, &corners, report).map_err(|error| {
            let rest = error
                .strip_prefix(op)
                .and_then(|e| e.strip_prefix(": "))
                .unwrap_or(&error);
            // The kernel's own words name the position moved to, which is
            // not where the contact is (the box is what matters here), and
            // for the part a hint about the insert's angles that belongs to
            // a cut: both are left out; anything said after them is kept.
            let what = match rest.split_once(" moving to r ") {
                Some((head, tail)) => {
                    let after = tail.split_once(", z ").map_or("", |(_, z)| {
                        z.trim_start_matches(|c: char| c.is_ascii_digit() || c == '.' || c == '-')
                    });
                    format!("{head}{after}")
                }
                None => rest.to_string(),
            }
            .replace("; check the insert's angles against the profile", "");
            format!(
                "{op}: the tool change from {previous:?} to {:?} is not clear: {what}. The change keeps the carriage where it is and the new tool's tip is only known to be within radius ±{} mm, z ±{} mm (tip_within_mm) of where the tool before it stopped (radius {}, z {}), so the new tool, insert and holder, is checked everywhere in that box and on its rapid from there to the start position (radius {}, z {}), against the stock, the part and the chuck. Start further from the work (the setup's initial_position_mm), or state a smaller tip_within_mm if every tool on the tool post is within it",
                tool.id, bound[0], bound[1], old[0], old[1], to[0], to[1]
            )
        })
    }

    /// Check and emit one straight move of the nose center.
    fn emit(
        &mut self,
        tool: &ToolGeom,
        op: &str,
        to: [f64; 2],
        kind: MoveKind,
        feed: Option<f64>,
        report: &mut TurnReport,
    ) -> Result<(), String> {
        self.travel(tool, op, None, to, kind, feed, report)
    }

    /// Check and emit one XZ arc of the nose center (#14): about `center`
    /// through `sweep` (radians from +z toward +r, positive = G3) to `to`.
    /// The program gets one G2/G3 block; the checks run on pieces of the arc
    /// no coarser than the chords it replaces (see `arc_steps`), each
    /// against the stock the pieces before it leave.
    #[allow(clippy::too_many_arguments)]
    fn emit_arc(
        &mut self,
        tool: &ToolGeom,
        op: &str,
        center: [f64; 2],
        sweep: f64,
        to: [f64; 2],
        kind: MoveKind,
        feed: Option<f64>,
        report: &mut TurnReport,
    ) -> Result<(), String> {
        self.travel(tool, op, Some((center, sweep)), to, kind, feed, report)
    }

    /// The move kernel: one line (`arc` None) or one XZ arc of the nose
    /// center, checked piece by piece and emitted as one motion with its
    /// stock change. Nothing is committed unless every piece passes.
    #[allow(clippy::too_many_arguments)]
    fn travel(
        &mut self,
        tool: &ToolGeom,
        op: &str,
        arc: Option<([f64; 2], f64)>,
        to: [f64; 2],
        kind: MoveKind,
        feed: Option<f64>,
        report: &mut TurnReport,
    ) -> Result<(), String> {
        if self.cancel.is_cancelled() {
            return Err(CANCELLED.into());
        }
        let from = self.position;
        if from == to && arc.is_none() && !self.standing {
            return Ok(());
        }
        let xz = |p: [f64; 2]| [p[1], 0., p[0]];
        let steps = match arc {
            None => vec![Step {
                points: if self.over.is_empty() {
                    vec![from, to]
                } else {
                    self.over.clone()
                },
                curves: vec![Curve::Line {
                    start: xz(from),
                    end: xz(to),
                }],
                sag: 0.,
                slack: 0.,
            }],
            Some((center, sweep)) => {
                // One nose following the arc while cutting: a grooving
                // blade's flat, a drill and a thread are swept as lines only.
                if matches!(kind, MoveKind::Rapid | MoveKind::Thread)
                    || tool.groove
                    || tool.axial
                    || tool.drill.is_some()
                {
                    return Err(format!(
                        "{op}: a lathe arc is a cutting move of a single-nose insert (not a rapid, a thread, a grooving blade or a drill); write this move as lines"
                    ));
                }
                arc_steps(from, to, center, sweep, self.job.tolerance_mm)
                    .map_err(|e| format!("{op}: {e}"))?
            }
        };
        let at = |shape: &[[f64; 2]], p: [f64; 2]| {
            shape
                .iter()
                .map(|q| [q[0] + p[0], q[1] + p[1]])
                .collect::<Vec<_>>()
        };
        // A convex shape carried along a step stays in the hull of its
        // poses at the step's points (the nose center stays in theirs).
        let carried = |shape: &[[f64; 2]], points: &[[f64; 2]]| {
            hull(points.iter().flat_map(|p| at(shape, *p)).collect())
        };
        let mut after = self.stock.clone();
        let mut touches = false;
        // What the cutting face keeps clear of stock while it cuts
        // (`rub.rs`): where it is and has been, and from there toward the
        // open side (outward outside, toward the axis in a bore).
        let shields: Vec<super::rub::Shield> = if kind == MoveKind::Rapid {
            vec![]
        } else {
            let open = if tool.inner { [0., -1.] } else { [0., 1.] };
            cutting_face(tool)
                .iter()
                .filter_map(|face| super::rub::Shield::new(face, open, self.guard))
                .collect()
        };
        // A solid boring bar's catalogue premises (#114). Its maximum bore
        // depth: the head's front end goes no deeper than that behind the
        // front of the stock that is left.
        if let Some([_, reach]) = tool.solid_bar {
            let cells = self.stock.cells();
            let front = (0..cells.len())
                .rev()
                .find(|&i| cells[i].outer.upper_mm > cells[i].inner.lower_mm)
                .map(|i| self.stock.bin(i)[1]);
            let end = tool
                .insert
                .iter()
                .flatten()
                .map(|p| p[0])
                .fold(f64::INFINITY, f64::min);
            let deepest = steps
                .iter()
                .flat_map(|step| &step.points)
                .map(|p| p[0] + end)
                .fold(f64::INFINITY, f64::min);
            if let Some(front) = front
                && front - deepest > reach + self.guard
            {
                return Err(format!(
                    "{op}: the solid boring bar {:?} would reach {:.3} mm into the bore (its head's end at z {deepest:.3}, the stock's front at z {front:.3}) moving to r {:.3}, z {:.3}, beyond its declared maximum bore depth of {reach} mm; use a bar with more usable length",
                    tool.id,
                    front - deepest,
                    to[1],
                    to[0]
                ));
            }
        }
        for step in &steps {
            let points = &step.points;
            let swept = |pieces: &[Vec<[f64; 2]>]| {
                pieces
                    .iter()
                    .map(|piece| carried(piece, points))
                    .collect::<Vec<_>>()
            };
            // The bodies' images over the step (each piece swept into the
            // hull of its poses, then imaged): the XZ projection bounds what
            // lies outside the tool's radius (a point's radius is at least
            // its |v|); the radial image (u, √(v² + y²)) of the vertices
            // bounds what lies beyond it (the radius is convex: exact at
            // vertices, never under).
            let image = |pieces: &[Vec<[f64; 3]>], radial: bool| {
                pieces
                    .iter()
                    .map(|piece| {
                        let ends = piece.iter().flat_map(|p| {
                            points.iter().map(move |c| {
                                let v = c[1] + p[1];
                                [c[0] + p[0], if radial { v.hypot(p[2]) } else { v }]
                            })
                        });
                        hull(ends.collect())
                    })
                    .collect::<Vec<_>>()
            };
            let face = swept(&tool.insert);
            let insert_proj = image(&tool.insert_body, false);
            let insert_rad = image(&tool.insert_body, true);
            // The holder's image the checks use: radial for a tool in a
            // bore, the projection for every other (only an insert's checks
            // read both).
            let holder_proj = if tool.inner {
                vec![]
            } else {
                image(&tool.holder_body, false)
            };
            let holder_rad = if tool.inner {
                image(&tool.holder_body, true)
            } else {
                holder_proj.clone()
            };
            // Drills and boring tools work in a bore: material lies beyond
            // them.
            let (insert, holder) = if tool.inner {
                (insert_rad.clone(), holder_rad.clone())
            } else {
                (insert_proj.clone(), holder_proj.clone())
            };
            // No tool part below the chuck face.
            let chuck = self.job.chuck_z_mm + self.guard;
            if insert.iter().chain(&holder).flatten().any(|p| p[0] < chuck) {
                // With a grip (#418) the jaws are on the work behind that
                // face: say so.
                let held = match &self.job.grip {
                    Some(grip) => format!(
                        ": its jaws hold the work over the {} mm behind that face (the setup's grip), which no tool may enter",
                        grip.length_mm
                    ),
                    None => String::new(),
                };
                return Err(format!(
                    "{op}: the tool would reach the chuck (z below {:.3}) moving to r {:.3}, z {:.3}{held}",
                    self.job.chuck_z_mm, to[1], to[0]
                ));
            }
            // Drills and boring tools work inside the part's bore (clear of
            // both walls); every other tool outside the part.
            let face_z = self.job.part.z_range()[1];
            // How far tool pieces reach into the part (outside tools) or out
            // of its bore (drills and boring tools).
            let into_part = |pieces: &[Vec<[f64; 2]>],
                             radial: &[Vec<[f64; 2]>]|
             -> Result<f64, String> {
                let mut worst = f64::NEG_INFINITY;
                for (piece, far) in pieces.iter().zip(radial) {
                    let below_face = piece.iter().any(|p| p[0] < face_z - self.guard);
                    worst = worst.max(if tool.axial && below_face {
                        // A face grooving blade below the face: inside a
                        // declared groove (its inner wall against the
                        // projection, its outer wall against the radial
                        // image).
                        in_face_groove(piece, face_z, &self.job.face_grooves, self.guard, Some(far))
                    } else if tool.inner {
                        let bore = self.bore.as_ref().ok_or_else(|| {
                            format!("{op}: drilling and boring need the part's bore (TurningJob.bore): the hole's half-section from the front face to its deepest point")
                        })?;
                        outside(bore, piece, self.guard)
                    } else {
                        self.part.penetration(piece, self.guard)
                    });
                }
                Ok(worst)
            };
            // Which flank of a grooving blade's body reaches farthest by
            // `measure` (given a piece's image the checks use and its radial
            // image), among those reaching beyond `floor` (refused on their
            // own). A corner shares its ends with the front and a side: it
            // is named only when it reaches farther than both.
            let flank_note = |floor: f64, measure: &FlankMeasure| -> String {
                let mut best = floor;
                let mut named: Vec<&str> = vec![];
                // The front and the sides first, the corners last.
                for corner in [false, true] {
                    for (name, points) in &tool.flanks {
                        if name.starts_with("corner") != corner {
                            continue;
                        }
                        let Some(reach) = measure(std::slice::from_ref(points)) else {
                            continue;
                        };
                        if reach > best + 1e-9 {
                            best = reach;
                            named = vec![name];
                        } else if reach > floor && reach >= best - 1e-9 && !corner {
                            named.push(name);
                        }
                    }
                }
                if named.is_empty() {
                    String::new()
                } else {
                    format!(
                        "; the body below the cutting face reaches farthest at the blade's {}",
                        named.join(" and its ")
                    )
                }
            };
            // A flank against the part: its image the checks use, and its
            // radial image.
            let flank_into_part = |piece: &[Vec<[f64; 3]>]| -> Option<f64> {
                let far = image(piece, true);
                let near = if tool.inner {
                    far.clone()
                } else {
                    image(piece, false)
                };
                if far[0].len() < 3 || near[0].len() < 3 {
                    return None;
                }
                into_part(&near, &far).ok()
            };
            let part = into_part(&insert, &insert_rad)?;
            if part > 0. {
                // Name a flank only when the body, not the cutting face
                // itself, is what reaches the part.
                let note = if into_part(&face, &face)? < part - 1e-9 {
                    flank_note(0., &flank_into_part)
                } else {
                    String::new()
                };
                // With a size tolerance (#113): say so when the insert at
                // its nominal size would have cleared.
                let size = match &tool.nominal_body {
                    Some((nominal, [d, m])) => {
                        let far = image(nominal, true);
                        let near = if tool.inner {
                            far.clone()
                        } else {
                            image(nominal, false)
                        };
                        if into_part(&near, &far)? <= 0. {
                            format!(
                                "; at its nominal size the insert clears: this is the reach of the largest insert its size tolerance allows (inscribed circle ±{d} mm, corner dimension m ±{m} mm), relative to its measured nose"
                            )
                        } else {
                            String::new()
                        }
                    }
                    None => String::new(),
                };
                return Err(format!(
                    "{op}: the insert would cut {part:.4} mm into the part moving to r {:.3}, z {:.3}; check the insert's angles against the profile{note}{size}",
                    to[1], to[0]
                ));
            }
            report.min_part_clearance_mm = report.min_part_clearance_mm.min(-part - self.guard);
            // The holder (and bar) against the part and its bore, wherever
            // it is relative to the insert (a face grooving blade's arm
            // stays out of the groove: its holder is checked like an outside
            // tool's).
            let holder_part = if tool.axial {
                holder
                    .iter()
                    .map(|piece| self.part.penetration(piece, self.guard))
                    .fold(f64::NEG_INFINITY, f64::max)
            } else {
                into_part(&holder, &holder_rad)?
            };
            if holder_part > 0. {
                return Err(format!(
                    "{op}: the holder would hit the part ({holder_part:.4} mm) moving to r {:.3}, z {:.3}",
                    to[1], to[0]
                ));
            }
            // The stock this step finds, on the tool's side: what every
            // part of the tool but its cutting face must be clear of until
            // the face has swept there (below).
            let found = (kind != MoveKind::Rapid).then(|| {
                if tool.inner {
                    stock_bore(&after)
                } else {
                    stock_envelope(&after)
                }
            });
            if kind != MoveKind::Rapid {
                // One nose; a grooving blade sweeps both corner noses and
                // its flat bottom (at both ends of the move).
                let line = |a: [f64; 2], b: [f64; 2]| Curve::Line {
                    start: xz(a),
                    end: xz(b),
                };
                let shift = |p: [f64; 2]| [p[0] + tool.blade, p[1]];
                let mut sweeps = step.curves.clone();
                if tool.blade != 0. {
                    sweeps.push(line(shift(from), shift(to)));
                    sweeps.push(line(from, shift(from)));
                    sweeps.push(line(to, shift(to)));
                }
                if tool.axial {
                    // The blade's certain removal: between its nose centers
                    // down to the lower nose, and the noses' full width
                    // above their centers (a ring the radius bounds cannot
                    // hold).
                    let (top, low) = (from[0].max(to[0]), from[0].min(to[0]));
                    let (v0, v1) = (from[1].min(to[1]), from[1].max(to[1]) + tool.blade);
                    after.remove_ring([low - tool.rn, top], [v0, v1]);
                    after.remove_ring([low, top], [v0 - tool.rn, v1 + tool.rn]);
                } else if let Some((radius, cone)) = tool.drill {
                    let changes = after.drill(from[0].min(to[0]), radius, cone);
                    after.apply(&changes)?;
                } else if kind == MoveKind::Thread {
                    // A helical thread leaves its crests: only the solid
                    // bound moves, to the insert tip's radius.
                    let changes = if tool.inner {
                        after.thread_cut_inner(from[0], to[0], to[1].max(from[1]) + tool.rn)
                    } else {
                        after.thread_cut(from[0], to[0], to[1].min(from[1]) - tool.rn)
                    };
                    after.apply(&changes)?;
                } else if let Some(back) = &tool.back {
                    // An insert moving straight meets material only through
                    // the part of its outline facing the motion. Where a
                    // non-cutting side faces forward it may meet stock
                    // first: its sweep must then stay clear of the stock
                    // there may still be. Trailing, it meets only what the
                    // cutting edges have already cut. (Along an arc piece
                    // the motion turns between its end tangents: a side that
                    // faces neither faces no direction between them.)
                    let mut reach = f64::NEG_INFINITY;
                    for (piece, normals) in back {
                        let leads = normals.iter().any(|normal| {
                            points.windows(2).any(|w| {
                                normal[0] * (w[1][0] - w[0][0]) + normal[1] * (w[1][1] - w[0][1])
                                    > 0.
                            })
                        });
                        if !leads {
                            continue;
                        }
                        let swept = carried(piece, points);
                        reach = reach.max(if tool.inner {
                            outside(&stock_bore(&after), &swept, self.guard)
                        } else {
                            stock_envelope(&after).penetration(&swept, self.guard)
                        });
                    }
                    if reach > 0. {
                        return Err(format!(
                            "{op}: the depth of cut reaches the insert's back, beyond its cutting edges ({reach:.4} mm) moving to r {:.3}, z {:.3}; take less per pass",
                            to[1], to[0]
                        ));
                    }
                    let side = if tool.inner {
                        TurnSide::Inner
                    } else {
                        TurnSide::Outer
                    };
                    // The region the insert sweeps: its nose (or noses)
                    // exactly, and each straight side's parallelogram,
                    // exactly.
                    for c in sweeps {
                        let changes = after.preview_within(
                            &c,
                            tool.rn,
                            side,
                            self.job.tolerance_mm,
                            step.slack,
                        )?;
                        after.apply(&changes)?;
                    }
                    // With a size tolerance (#113): material may be gone
                    // wherever the largest insert's sides sweep (nothing
                    // certain); it is certainly gone only where every
                    // insert's edges do (`edges`: the least insert's).
                    for e in &tool.possible {
                        let changes =
                            after.preview_polygon(&carried(e, points), side, f64::INFINITY);
                        after.apply(&changes)?;
                    }
                    for e in &tool.edges {
                        if step.sag == 0. {
                            let piece = carried(e, points);
                            let changes = after.preview_polygon(&piece, side, 0.);
                            after.apply(&changes)?;
                            continue;
                        }
                        // Along an arc piece a side sweeps a curved band:
                        // material may be gone anywhere in the hull of its
                        // poses (nothing certain: infinite excess), and is
                        // certainly gone inside the band (`certain_band`).
                        let changes =
                            after.preview_polygon(&carried(e, points), side, f64::INFINITY);
                        after.apply(&changes)?;
                        if let Some(band) = certain_band(e, points, step.sag, step.slack) {
                            let changes = after.preview_polygon(&band, side, 0.);
                            after.apply(&changes)?;
                        }
                    }
                } else {
                    let side = if tool.inner {
                        TurnSide::Inner
                    } else {
                        TurnSide::Outer
                    };
                    for c in sweeps {
                        let changes = after.preview_within(
                            &c,
                            tool.rn,
                            side,
                            self.job.tolerance_mm,
                            step.slack,
                        )?;
                        after.apply(&changes)?;
                    }
                }
            }
            // The holder against the stock this step leaves (a rapid: the
            // stock as it is). Where it is while the step cuts is checked
            // further down.
            let stock = stock_envelope(&after);
            let open = stock_bore(&after);
            let holder_hit = holder
                .iter()
                .map(|piece| {
                    if tool.inner {
                        // The bar or drill body inside the bore the stock
                        // has opened.
                        outside(&open, piece, self.guard)
                    } else {
                        stock.penetration(piece, self.guard)
                    }
                })
                .fold(f64::NEG_INFINITY, f64::max);
            if holder_hit > 0. {
                return Err(format!(
                    "{op}: the holder would hit the stock ({holder_hit:.4} mm) moving to r {:.3}, z {:.3}",
                    to[1], to[0]
                ));
            }
            report.min_holder_clearance_mm =
                report.min_holder_clearance_mm.min(-holder_hit - self.guard);
            // A solid boring bar's minimum bore (#114), a catalogue premise
            // held besides the geometry above: where its corner cuts, the
            // bore this step leaves (as far as the stock may be open there)
            // is at least the catalogue's.
            if let Some([least, _]) = tool.solid_bar
                && kind != MoveKind::Rapid
            {
                let spec = after.spec();
                for c in points {
                    if !(spec.z_min_mm..=spec.z_max_mm).contains(&c[0]) {
                        continue;
                    }
                    let i = (((c[0] - spec.z_min_mm) / spec.cell_mm) as usize)
                        .min(after.cells().len() - 1);
                    let cell = after.cells()[i];
                    let bore = 2. * cell.inner.upper_mm;
                    if cell.outer.upper_mm > cell.inner.lower_mm && bore < least - 2. * self.guard {
                        return Err(format!(
                            "{op}: the solid boring bar {:?} would cut in a bore of {bore:.3} mm at z {:.3}, below its declared minimum bore of {least} mm, moving to r {:.3}, z {:.3}; open the hole to at least the minimum first, or use a smaller bar",
                            tool.id, c[0], to[1], to[0]
                        ));
                    }
                }
            }
            // Every part of the tool but its cutting face, at every instant
            // of the step, against the stock as it is at that instant
            // (#220; `rub.rs` states the condition and its closed form): a
            // piece may be where the step found stock only while it is in
            // the space the face has swept by then (a straight step) or
            // under the face where it is (an arc piece, a thread). What is
            // exposed otherwise must be out of the stock the step found:
            // the heel beside or ahead of the edge, a head leading the
            // insert, a bar's far side before the cut has opened the bore
            // there. (The holder's check above, against the stock the step
            // leaves, stays as it was and gives the report its clearance.)
            if let Some(found) = &found {
                let into = |polygon: &[[f64; 2]]| {
                    if tool.inner {
                        outside(found, polygon, self.guard)
                    } else {
                        found.penetration(polygon, self.guard)
                    }
                };
                // How far a piece (its 3D vertices; `swept`: its image over
                // the whole step) reaches into the stock the step found
                // while exposed.
                let exposed = |piece: &[[f64; 3]], swept: &[[f64; 2]]| -> f64 {
                    let whole = into(swept);
                    if whole <= 0. {
                        return whole;
                    }
                    let pose = |c: [f64; 2]| {
                        piece
                            .iter()
                            .map(|p| {
                                let v = c[1] + p[1];
                                [c[0] + p[0], if tool.inner { v.hypot(p[2]) } else { v }]
                            })
                            .collect::<Vec<_>>()
                    };
                    let parts = if let [a, b] = points[..] {
                        // Outside, and in a bore at one radius, the image
                        // moves as it is.
                        let by = [b[0] - a[0], b[1] - a[1]];
                        let start = hull(pose(a));
                        let end = if !tool.inner || by[1] == 0. {
                            start.iter().map(|p| [p[0] + by[0], p[1] + by[1]]).collect()
                        } else {
                            hull(pose(b))
                        };
                        super::rub::exposed_line(
                            &start,
                            &end,
                            &shields,
                            a,
                            by,
                            // A thread's crests stay where the insert has
                            // passed.
                            kind != MoveKind::Thread,
                        )
                    } else {
                        // An arc piece: the piece in the tool's frame at
                        // any of its poses (a point's image relative to the
                        // nose is a convex function of the nose's radius:
                        // highest at one of the step's points), less the
                        // face, carried along the step.
                        let local = points
                            .iter()
                            .flat_map(|c| pose(*c).into_iter().map(|q| [q[0] - c[0], q[1] - c[1]]))
                            .collect::<Vec<_>>();
                        super::rub::exposed_fixed(&local, &shields)
                            .iter()
                            .map(|part| carried(part, points))
                            .collect()
                    };
                    parts
                        .iter()
                        .map(|part| into(part))
                        .fold(f64::NEG_INFINITY, f64::max)
                };
                let reach = |pieces: &[Vec<[f64; 3]>], swept: &[Vec<[f64; 2]>]| {
                    pieces
                        .iter()
                        .zip(swept)
                        .map(|(piece, swept)| exposed(piece, swept))
                        .fold(f64::NEG_INFINITY, f64::max)
                };
                let holder_rub = reach(&tool.holder_body, &holder);
                if holder_rub > 0. {
                    return Err(format!(
                        "{op}: the holder would hit stock the cutting edge has not yet cut away ({holder_rub:.4} mm into the stock as this move finds it) moving to r {:.3}, z {:.3}: that part of it is ahead of or beside the insert's cutting face, not behind it; take less per pass, or use a holder that stays behind its insert here",
                        to[1], to[0]
                    ));
                }
                let body_rub = reach(&tool.insert_body, &insert);
                if body_rub > 0. {
                    let flank_rub = |piece: &[Vec<[f64; 3]>]| -> Option<f64> {
                        let swept = image(piece, tool.inner);
                        (swept[0].len() >= 3).then(|| exposed(&piece[0], &swept[0]))
                    };
                    let note = flank_note(0., &flank_rub);
                    // With a size tolerance (#113): say so when the insert
                    // at its nominal size would have cleared.
                    let size = match &tool.nominal_body {
                        Some((nominal, [d, m]))
                            if reach(nominal, &image(nominal, tool.inner)) <= 0. =>
                        {
                            format!(
                                "; at its nominal size the insert clears: this is the reach of the largest insert its size tolerance allows (inscribed circle ±{d} mm, corner dimension m ±{m} mm), relative to its measured nose"
                            )
                        }
                        _ => String::new(),
                    };
                    let (what, fix) = if tool.solid_bar.is_some() {
                        (
                            "the solid boring bar's head away from its cutting edge",
                            "a smaller bar, or a larger hole first",
                        )
                    } else {
                        (
                            "the insert's body below its cutting face",
                            "a thinner or more positive insert, or a different seat",
                        )
                    };
                    return Err(format!(
                        "{op}: {what} would rub the stock ({body_rub:.4} mm into stock the cutting edge has not cut away at that moment, measured in the stock as this move finds it) moving to r {:.3}, z {:.3}; it needs more clearance here ({fix}){note}{size}",
                        to[1], to[0]
                    ));
                }
            }
            touches |= insert.iter().any(|piece| {
                if tool.inner {
                    // Inside the bore the stock certainly has open.
                    outside(&open, piece, self.guard) > 0.
                } else {
                    stock.penetration(piece, self.guard) > 0.
                }
            });
        }
        // A rapid straight back along the last cutting move's line (out of a
        // groove or plunge) passes only through space that move's insert
        // swept: certified clear of the stock.
        let retraces = self.last_cut.is_some_and(|(a, b)| {
            let (d, e) = (
                [b[0] - a[0], b[1] - a[1]],
                [to[0] - from[0], to[1] - from[1]],
            );
            from == b
                && (d[0] * e[1] - d[1] * e[0]).abs()
                    <= 1e-12 * (1. + d[0].abs() + d[1].abs()) * (1. + e[0].abs() + e[1].abs())
                && d[0] * e[0] + d[1] * e[1] < 0.
        });
        // Pulling straight out at the end of a threading pass: the insert is
        // in the groove it is cutting at that spindle angle (the crests are
        // elsewhere around), as every threading cycle does.
        let pullout = self.last_thread == Some(from)
            && to[0] == from[0]
            && if tool.inner {
                to[1] < from[1]
            } else {
                to[1] > from[1]
            };
        if kind == MoveKind::Rapid && !retraces && !pullout && touches {
            if let Some(touched) = &mut self.asking {
                // Asked by `beside_stock`: answered, nothing refused.
                *touched = true;
                return Ok(());
            }
            return Err(format!(
                "{op}: a rapid would touch the stock moving to r {:.3}, z {:.3}",
                to[1], to[0]
            ));
        }
        if self.standing {
            // The tool where it stands is clear; there is no move to emit.
            return Ok(());
        }
        // Only a straight cut's line can be retraced by a rapid.
        self.last_cut = (kind != MoveKind::Rapid && arc.is_none()).then_some((from, to));
        self.last_thread = (kind == MoveKind::Thread).then_some(to);
        let delta = TurnDelta {
            motion_id: self.next_id,
            changes: if kind == MoveKind::Rapid {
                vec![]
            } else {
                self.stock.changes_to(&after)
            },
            rings: if kind == MoveKind::Rapid {
                vec![]
            } else {
                after.rings()[self.stock.rings().len()..].to_vec()
            },
        };
        if kind != MoveKind::Rapid {
            self.stock = after;
            report.cut_length_mm += match arc {
                None => (to[0] - from[0]).hypot(to[1] - from[1]),
                Some((c, sweep)) => (from[0] - c[0]).hypot(from[1] - c[1]) * sweep.abs(),
            };
        }
        self.deltas.push(delta);
        // `feed` is per revolution: per minute at the highest spindle speed
        // along the move (constant surface speed turns faster inward).
        // The program moves the controlled point (the controller's CSS
        // follows its X): the nose center's path translated by the tip
        // offset, so an arc stays an arc of the same radius and sweep.
        let t = tool.tip;
        let tip = |p: [f64; 2]| [p[1] + t[1], 0., p[0] + t[0]];
        let start = [self.emitted[0], 0., self.emitted[1]];
        let mut end = tip(to);
        if arc.is_none() {
            // A line that keeps the nose's radius or z keeps the program's:
            // it stays a move along one axis whatever the start's rounding.
            if to[1] == from[1] {
                end[0] = start[0];
            }
            if to[0] == from[0] {
                end[2] = start[2];
            }
        }
        self.emitted = [end[0], end[2]];
        let curve = match arc {
            None => Curve::Line { start, end },
            Some((c, sweep)) => Curve::Arc {
                start,
                end,
                center: tip(c),
                plane: Plane::Xz,
                sweep_rad: sweep,
            },
        };
        let top = match self.spindle {
            Spin::Rpm(r) => r,
            Spin::Css(v, max) => crate::motion::css_rpm_bound(&curve, v, max),
        };
        self.events.push(Event::Motion {
            motion: Motion {
                id: self.next_id,
                operation: op.into(),
                tool: tool.id.clone(),
                curve,
                kind,
                feed_mm_min: feed.map(|f| f * top),
            },
        });
        self.next_id += 1;
        report.moves += 1;
        self.position = to;
        Ok(())
    }
}

/// One checked piece of a move.
struct Step {
    /// The nose center stays in the hull of these: a line's two ends; an arc
    /// piece's two ends and the corner of its end tangents between them
    /// (the first three points).
    points: Vec<[f64; 2]>,
    /// The nose center's path over the piece (the stock's cut).
    curves: Vec<Curve>,
    /// An arc piece's sagitta: how far it bulges from its chord (0: a line).
    sag: f64,
    /// How far the actual path may stray from `curves` (an arc whose end is
    /// not exactly on its circle; 0 for a line).
    slack: f64,
}

/// The pieces an arc of the nose center is checked in: from `from` about
/// `center` through `sweep` (radians from +z toward +r) to `to`.
///
/// Each piece's hull is its two ends and the corner of the tangents at them
/// (the arc lies inside that triangle, so a convex shape carried along the
/// piece stays inside the hull of its three poses). The pieces are those
/// `chain` approximates the same arc with (sagitta at most `tolerance / 4`;
/// more only where that would leave a piece over a quarter turn). `chain`'s
/// chords run from tangent corner to tangent corner through the piece ends,
/// so everything they swept lies in these hulls: a check passes on the arc
/// only where it passed on the chords.
///
/// An end off the start's circle (within `tolerance`: an arc read back from
/// rounded words; a planned one is off by rounding errors only) is what a
/// controller reaches by blending the radius from the start's to the end's
/// (LinuxCNC interp_arc.cc: a spiral; docs/posts.md). Every piece's hull
/// then also holds its triangle at the end's radius (any path between the
/// two circles stays inside), the stock allows for a path that far from the
/// start's circle (`slack`), and the last piece ends on `to`.
fn arc_steps(
    from: [f64; 2],
    to: [f64; 2],
    center: [f64; 2],
    sweep: f64,
    tolerance: f64,
) -> Result<Vec<Step>, String> {
    use std::f64::consts::{FRAC_PI_2, TAU};
    let r = (from[0] - center[0]).hypot(from[1] - center[1]);
    if !(r.is_finite() && r >= 1e-6 && sweep.is_finite() && (1e-12..=TAU).contains(&sweep.abs())) {
        return Err(
            "a lathe arc needs a radius of at least 1e-6 mm and a sweep of at most one turn".into(),
        );
    }
    let a0 = (from[1] - center[1]).atan2(from[0] - center[0]);
    let on = |a: f64, radius: f64| [center[0] + radius * a.cos(), center[1] + radius * a.sin()];
    let nominal = on(a0 + sweep, r);
    let slack = (nominal[0] - to[0]).hypot(nominal[1] - to[1]);
    if !matches!(
        slack.partial_cmp(&tolerance),
        Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
    ) {
        return Err(format!(
            "the arc's end (r {:.4}, z {:.4}) is not on its circle and sweep within the tolerance {tolerance}",
            to[1], to[0]
        ));
    }
    let r_end = (to[0] - center[0]).hypot(to[1] - center[1]);
    // At most a quarter turn per piece: its tangents meet at a corner.
    let n = ((sweep.abs() * (r / (2. * tolerance)).sqrt()).ceil() as usize)
        .max((sweep.abs() / FRAC_PI_2).ceil() as usize)
        .clamp(1, 4096);
    let step = sweep / n as f64;
    let grow = 1. / (step.abs() / 2.).cos();
    let xz = |p: [f64; 2]| [p[1], 0., p[0]];
    Ok((0..n)
        .map(|k| {
            let (a, b) = (a0 + step * k as f64, a0 + step * (k + 1) as f64);
            let p = if k == 0 { from } else { on(a, r) };
            let q = on(b, r);
            let mut points = vec![p, on((a + b) / 2., r * grow), q];
            let mut curves = vec![Curve::Arc {
                start: xz(p),
                end: xz(q),
                center: xz(center),
                plane: Plane::Xz,
                sweep_rad: step,
            }];
            if r_end != r {
                points.extend([on(a, r_end), on((a + b) / 2., r_end * grow), on(b, r_end)]);
            }
            if k + 1 == n && q != to {
                points.push(to);
                curves.push(Curve::Line {
                    start: xz(q),
                    end: xz(to),
                });
            }
            Step {
                points,
                curves,
                sag: r * (1. - (step.abs() / 2.).cos()),
                slack,
            }
        })
        .collect())
}

/// A convex region certainly swept by the straight side `e` of an insert
/// (relative to the nose center) while the nose center follows an arc piece
/// from near `points[0]` to near `points[2]`: a path that starts and ends
/// within `slack` of those and stays within `sag + slack` of their chord.
///
/// The side carried along the chord sweeps a parallelogram; along the path
/// each pose is a chord pose shifted by h·n (n the chord's normal,
/// |h| <= H = sag + slack). With n = α·ê + β·ĉ (ê along the side, ĉ along
/// the chord; α = 1 / (ê·n), β = -α (ê·ĉ)), the path's pose at chord
/// position a is the side at a + β·h along the chord, shifted α·h along
/// itself. a + β·h runs continuously from within slack·(1 + |β|) of the
/// chord's start to within that of its end, so it takes every value τ in
/// between; there the side's point s - α·h is at the parallelogram's point
/// (s, τ), and it is on the side whenever s is at least |α|·H from both of
/// its ends. So the side shortened by H / |ê·n| at each end, carried along
/// the chord shortened by slack·(1 + |β|) at each end, is swept.
fn certain_band(
    e: &[[f64; 2]; 2],
    points: &[[f64; 2]],
    sag: f64,
    slack: f64,
) -> Option<Vec<[f64; 2]>> {
    let (p, q) = (points[0], points[2]);
    let d = [e[1][0] - e[0][0], e[1][1] - e[0][1]];
    let chord = [q[0] - p[0], q[1] - p[1]];
    let (l, c) = (d[0].hypot(d[1]), chord[0].hypot(chord[1]));
    if !(l > 0. && c > 0.) {
        return None;
    }
    let (ue, uc) = ([d[0] / l, d[1] / l], [chord[0] / c, chord[1] / c]);
    let alpha = 1. / (-ue[0] * uc[1] + ue[1] * uc[0]);
    let beta = -alpha * (ue[0] * uc[0] + ue[1] * uc[1]);
    let trim = alpha.abs() * (sag + slack);
    let cut = slack * (1. + beta.abs());
    if !(trim.is_finite() && cut.is_finite() && 2. * trim < l && 2. * cut < c) {
        return None;
    }
    let (a, b) = (
        [e[0][0] + trim * ue[0], e[0][1] + trim * ue[1]],
        [e[1][0] - trim * ue[0], e[1][1] - trim * ue[1]],
    );
    let (p, q) = (
        [p[0] + cut * uc[0], p[1] + cut * uc[1]],
        [q[0] - cut * uc[0], q[1] - cut * uc[1]],
    );
    Some(hull(vec![
        [a[0] + p[0], a[1] + p[1]],
        [b[0] + p[0], b[1] + p[1]],
        [a[0] + q[0], a[1] + q[1]],
        [b[0] + q[0], b[1] + q[1]],
    ]))
}

/// Chain points of an offset path (arcs as chords within `sag`, pushed
/// outward so the chain stays at least the offset away).
fn chain(path: &[Seg], sag: f64) -> Vec<[f64; 2]> {
    let mut points: Vec<[f64; 2]> = vec![];
    for s in path {
        match *s {
            Seg::Line { a, b } => {
                if points.last() != Some(&a) {
                    points.push(a);
                }
                points.push(b);
            }
            Seg::Arc { a, b, c, sweep } => {
                let r = (a[0] - c[0]).hypot(a[1] - c[1]);
                let a0 = (a[1] - c[1]).atan2(a[0] - c[0]);
                let n = ((sweep.abs() * (r / (8. * sag)).sqrt()).ceil() as usize).clamp(1, 4096);
                let step = sweep / n as f64;
                // Corners of the tangent lines: the chords stay outside the
                // arc, so the nose never comes closer than the offset.
                let grow = r / (step.abs() / 2.).cos();
                if points.last() != Some(&a) {
                    points.push(a);
                }
                for k in 0..n {
                    let t = a0 + step * (k as f64 + 0.5);
                    points.push([c[0] + grow * t.cos(), c[1] + grow * t.sin()]);
                }
                points.push(b);
            }
        }
    }
    points
}

/// Whether a finishing path's segment is cut as one native arc (G2/G3,
/// #14) rather than as `chain`'s chords: an arc that `chain` would need
/// more than one step for at the chord sagitta `sag` (a flatter one is a
/// straight move within the tolerance already), followed by a single nose
/// (a grooving blade's flat bottom does not follow an arc).
fn native_arc(tool: &ToolGeom, seg: &Seg, sag: f64) -> bool {
    let Seg::Arc { a, c, sweep, .. } = *seg else {
        return false;
    };
    let r = (a[0] - c[0]).hypot(a[1] - c[1]);
    !tool.groove
        && !tool.axial
        && tool.drill.is_none()
        && r >= 1e-6
        && sweep.abs() <= std::f64::consts::TAU
        && sweep.abs() * (r / (8. * sag)).sqrt() > 1.
}

/// The least coordinate (`axis` 0: z, 1: r) along a segment.
fn seg_low(seg: &Seg, axis: usize) -> f64 {
    let ends = seg.start()[axis].min(seg.end()[axis]);
    let Seg::Arc { a, c, sweep, .. } = *seg else {
        return ends;
    };
    use std::f64::consts::{FRAC_PI_2, PI, TAU};
    // The circle's lowest point along the axis, if the arc passes it.
    let lowest = if axis == 0 { PI } else { -FRAC_PI_2 };
    let a0 = (a[1] - c[1]).atan2(a[0] - c[0]);
    let travel = if sweep > 0. {
        (lowest - a0).rem_euclid(TAU)
    } else {
        (a0 - lowest).rem_euclid(TAU)
    };
    if travel <= sweep.abs() {
        ends.min(c[axis] - (a[0] - c[0]).hypot(a[1] - c[1]))
    } else {
        ends
    }
}

/// Where an axial roughing pass at radius `v` ends: the largest z (u) at
/// which the offset chain is beyond `v`, on the part's side of the pass
/// (above it outside; below it in a bore, `inner`). None: the chain is
/// nowhere beyond `v`.
///
/// Each roughing pass is stopped where it meets the path with its
/// allowances (Haas Lathe Programming Manual, Haas Factory Outlet, rev.
/// 12/2024, "G71 O.D./I.D. Stock Removal Cycle", Type I details, p. 32:
/// "Each roughing pass is stopped before it intersects the programmed tool
/// path allowing for both roughing and finishing allowances"). The chain is
/// that path with the allowance and the nose radius, so the pass may run to
/// the first point where the chain leaves the level toward the part, and
/// no further.
///
/// A pass at a diameter's own level runs along the diameter: a point counts
/// as beyond only from 1e-9 past the level, and a segment none of whose
/// ends is beyond is not met (it stays on or below the level). A segment
/// with one end beyond is beyond the level from where it leaves the level
/// to that end, so the pass may run to the larger z of the two: the beyond
/// end's, or where the segment leaves the level. That is the point where
/// it crosses the level when its other end lies below the level, and that
/// other end itself when it lies on the level (within the 1e-9): a taper
/// after a diameter, or the first rising chord of an arc tangent to it,
/// starts on the diameter's level (#426). Only the far end of such a
/// segment was once taken there, so the diameter's pass ran on along the
/// taper into the part. (A shoulder's two ends have one z, which is why a
/// square shoulder never showed it.)
fn first_reach(points: &[[f64; 2]], v: f64, inner: bool) -> Option<f64> {
    let mut best: Option<f64> = None;
    let mut take = |u: f64| best = Some(best.map_or(u, |b: f64| b.max(u)));
    // How far a radius lies past the level toward the part: above it
    // outside, below it in a bore.
    let past = |r: f64| if inner { v - r } else { r - v };
    for w in points.windows(2) {
        let (p, q) = (w[0], w[1]);
        let (bp, bq) = (past(p[1]) > 1e-9, past(q[1]) > 1e-9);
        if bp {
            take(p[0]);
        }
        if bq {
            take(q[0]);
        }
        if bp != bq {
            // `on` is the end that is not beyond, `off` the one that is.
            let (on, off) = if bp { (q, p) } else { (p, q) };
            take(if past(on[1]) < 0. {
                on[0] + (v - on[1]) / (off[1] - on[1]) * (off[0] - on[0])
            } else {
                on[0]
            });
        }
    }
    best
}

/// How steeply an outside tool's nose centre can follow a profile toward
/// the chuck (#450), radians from the axis: `down` where the profile falls
/// toward the chuck, else where it rises. Derived from the insert as the
/// move checks model it (its outline and its body's image on the centre
/// plane, relative to the nose centre): the nose, a nose radius from the
/// profile's offset, is the insert's lowest point across the profile up to
/// that angle, so no other part of it reaches below the nose's offset.
/// Falling, the side that limits it is the one trailing the nose (an ISO
/// insert's trailing edge: 180 degrees less the approach and included
/// angles); rising, the one leading it. At most 90 degrees: a single-valued
/// profile is never steeper.
fn follow_limit(tool: &ToolGeom, down: bool) -> f64 {
    let points = tool
        .insert
        .iter()
        .flatten()
        .copied()
        .chain(tool.insert_body.iter().flatten().map(|p| [p[0], p[1]]));
    follow_limit_of(tool.rn, points, down)
}

/// `follow_limit` of an insert given by its points on the centre plane,
/// (u, v) relative to the centre of its nose of radius `rn`, the profile
/// below it (toward -v).
fn follow_limit_of(rn: f64, points: impl Iterator<Item = [f64; 2]>, down: bool) -> f64 {
    use std::f64::consts::{FRAC_PI_2, TAU};
    // The nose's own vertices: its circumscribed polygon (`tool::circumscribed`,
    // steps of at most 2 degrees), as `cutting_face` takes them.
    let nose = rn / 1f64.to_radians().cos() * (1. + 1e-9) + 1e-12;
    let mut limit = FRAC_PI_2;
    for x in points {
        let rho = x[0].hypot(x[1]);
        if rho <= nose {
            continue;
        }
        // Across a profile at angle t, the insert reaches past the nose's
        // offset at x where x's angle lies within acos(rn / rho) of the
        // direction into the profile: t from the axis, falling (that
        // direction turned from straight down toward +z), or rising.
        let half = (rn / rho).acos();
        let phi = x[1].atan2(x[0]);
        let centre = if down {
            phi + FRAC_PI_2
        } else {
            -(phi + FRAC_PI_2)
        };
        for k in [-1., 0., 1.] {
            let (lo, hi) = (centre + k * TAU - half, centre + k * TAU + half);
            if lo < 0. && hi > 0. {
                return 0.;
            }
            if lo >= 0. {
                limit = limit.min(lo);
            }
        }
    }
    limit
}

/// What a roughing pass does behind where its axial cut is stopped (#450).
#[derive(Default)]
struct Behind {
    /// The nose centre's feed moves after the stop: along the path over the
    /// rise that stopped the pass and down it to the pass's level, along the
    /// level until the path rises above it again (then over that rise the
    /// same way), to the window's end. Empty: the pass ends at its stop.
    moves: Vec<[f64; 2]>,
    /// The highest point of the rise the pass ended at without going over
    /// it: no pass at or below its level gets behind it.
    blocked: Option<[f64; 2]>,
}

/// Behind a larger front: a stock removal cycle of type II (#450). A pass
/// at radius `v` stopped where the nose-centre path `points` (front to
/// back, z falling) rises above it goes on along the path, over the rise
/// and down its far side to `v`, a feed move along the profile, then along
/// `v` toward the chuck until the path rises above `v` again (gone over the
/// same way) or the window ends at `z_end`. "After each pass along the Z
/// axis, the tool will follow the path defined by PQ" (Haas Lathe
/// Programming Manual, Haas Factory Outlet, rev. 12/2024, "G71 O.D./I.D.
/// Stock Removal Cycle", Type II, p. 32), the profile not being monotonic
/// in X there.
///
/// A rise is gone over only where the tool can follow all of it, from where
/// the pass meets it down to the pass's level: no stretch of it steeper
/// than `limits` (falling and rising, from `follow_limit`), which a wall
/// facing the chuck (straight down, as behind a collar) always is. Where it
/// cannot, the pass ends at the rise, as type I passes do, and the rise's
/// highest point is returned as `blocked`: what lies behind it below its
/// top is left (for a sharper insert, a groove or the part's other
/// chucking), as it always was. Planning the pass down it would cut into
/// the part. The first rise is `blocked` too when the path stands above the
/// pass where it starts (the first point), or ends above it.
///
/// Where the window ends on a rise, the rise is followed only as far as it
/// falls: one that only climbs to the window's end (a profile not getting
/// smaller toward the chuck) is left to type I.
fn behind_stop(points: &[[f64; 2]], v: f64, z_end: f64, [fall, climb]: [f64; 2]) -> Behind {
    let beyond = |p: [f64; 2]| p[1] - v > 1e-9;
    // Where a segment leaving the level (from `on`, not beyond it, to
    // `off`) meets it: `first_reach`'s rule.
    let level_at = |on: [f64; 2], off: [f64; 2]| {
        if on[1] < v {
            [on[0] + (v - on[1]) / (off[1] - on[1]) * (off[0] - on[0]), v]
        } else {
            [on[0], v]
        }
    };
    let highest = |stretch: &[[f64; 2]]| {
        stretch
            .iter()
            .copied()
            .reduce(|a, p| if p[1] > a[1] { p } else { a })
    };
    // A stretch the tool follows: toward the chuck, falling no steeper than
    // `fall` and rising no steeper than `climb` (radians from the axis).
    let follows = |p: [f64; 2], q: [f64; 2]| {
        let (du, dv) = (p[0] - q[0], q[1] - p[1]);
        if du < -1e-9 {
            return false;
        }
        if dv < 0. {
            (-dv).atan2(du) <= fall + 1e-9
        } else {
            dv.atan2(du) <= climb + 1e-9
        }
    };
    let n = points.len();
    let Some(first) = points.iter().position(|&p| beyond(p)) else {
        return Behind::default();
    };
    if first == 0 {
        let rise: Vec<_> = points.iter().copied().take_while(|&p| beyond(p)).collect();
        return Behind {
            moves: vec![],
            blocked: highest(&rise),
        };
    }
    let mut moves = vec![];
    let mut k = first;
    let mut at = level_at(points[k - 1], points[k]);
    loop {
        if at[0] <= z_end {
            return Behind {
                moves,
                blocked: None,
            };
        }
        // The rise: `points[k..j]` beyond the level, `j` the first after
        // them that is not (or the path's end).
        let j = (k..n).find(|&m| !beyond(points[m])).unwrap_or(n);
        let mut rise = vec![at];
        let mut window_end = false;
        for m in k..=j.min(n - 1) {
            let (p, q) = (points[m - 1], points[m]);
            let q = if m == j { level_at(q, p) } else { q };
            if q[0] < z_end {
                rise.push(chucking::cut(p, q, z_end));
                window_end = true;
                break;
            }
            rise.push(q);
        }
        if j == n && !window_end {
            // The path ends above the level: no descent to follow.
            return Behind {
                moves,
                blocked: highest(&rise),
            };
        }
        if window_end {
            match rise.windows(2).rposition(|w| w[1][1] < w[0][1] - 1e-9) {
                Some(last) => rise.truncate(last + 2),
                None => {
                    return Behind {
                        moves,
                        blocked: None,
                    };
                }
            }
        }
        if !rise.windows(2).all(|w| follows(w[0], w[1])) {
            return Behind {
                moves,
                blocked: highest(&rise),
            };
        }
        moves.extend_from_slice(&rise[1..]);
        if window_end {
            return Behind {
                moves,
                blocked: None,
            };
        }
        // Along the level to where the path rises above it again.
        match (j + 1..n).find(|&m| beyond(points[m])) {
            Some(m) if level_at(points[m - 1], points[m])[0] > z_end => {
                at = level_at(points[m - 1], points[m]);
                moves.push(at);
                k = m;
            }
            _ => {
                moves.push([z_end, v]);
                return Behind {
                    moves,
                    blocked: None,
                };
            }
        }
    }
}

/// A dip in a roughing path that the insert cannot follow down, bridged
/// (#463).
#[derive(Clone, Copy, Debug)]
struct Dip {
    /// The bridge's z range on the nose-centre path, ascending.
    path: [f64; 2],
    /// The profile's z range under it, ascending: from the profile point
    /// the bridge leaves the path above to the one it comes down on it
    /// above (each the profile's point nearest that path point: the
    /// offset's point a nose radius and allowance from it).
    left: [f64; 2],
}

/// The z of the point of the profile `segs` nearest to `p` (lines and
/// arcs, each exactly).
fn nearest_z(segs: &[Seg], p: [f64; 2]) -> f64 {
    use std::f64::consts::TAU;
    let dist = |q: [f64; 2]| (q[0] - p[0]).hypot(q[1] - p[1]);
    let mut best = (f64::INFINITY, p[0]);
    let mut take = |q: [f64; 2]| {
        let d = dist(q);
        if d < best.0 {
            best = (d, q[0]);
        }
    };
    for seg in segs {
        take(seg.start());
        take(seg.end());
        match *seg {
            Seg::Line { a, b } => {
                let e = [b[0] - a[0], b[1] - a[1]];
                let l2 = e[0] * e[0] + e[1] * e[1];
                if l2 > 0. {
                    let s = (((p[0] - a[0]) * e[0] + (p[1] - a[1]) * e[1]) / l2).clamp(0., 1.);
                    take([a[0] + s * e[0], a[1] + s * e[1]]);
                }
            }
            Seg::Arc { a, c, sweep, .. } => {
                let r = (a[0] - c[0]).hypot(a[1] - c[1]);
                let phi = (p[1] - c[1]).atan2(p[0] - c[0]);
                let a0 = (a[1] - c[1]).atan2(a[0] - c[0]);
                let rel = if sweep > 0. { phi - a0 } else { a0 - phi };
                if rel.rem_euclid(TAU) <= sweep.abs() {
                    take([c[0] + r * phi.cos(), c[1] + r * phi.sin()]);
                }
            }
        }
    }
    best.1
}

/// The nose-centre path `points` (front to back, z falling) with each dip
/// the insert cannot follow bridged (#463), for a roughing pass to descend
/// along behind a larger front: a stretch falling toward the chuck more
/// steeply than `fall` (from `follow_limit`), from where it starts along
/// the line falling at `fall` to where the path comes back up to that line
/// on a stretch rising toward the chuck (the dip's far side: a groove's
/// back wall); and then the same, mirrored, for a stretch rising more
/// steeply than `climb`, back from where it ends. The bridges are made as
/// `finish_reach` makes them (#458), here on the planner's chain of the
/// path: each meets the chain first where it comes down on it, so it
/// passes over the dip and never below the chain, and across it the nose
/// is the insert's lowest point (`follow_limit`). The move checks still
/// check every move along them.
///
/// Only a dip is bridged. Where the line meets the path first on a stretch
/// that does not rise (a step down to a smaller diameter, a steep taper
/// ending on one) or never meets it again, the steep stretch is kept: it
/// is a descent the insert cannot follow, not a recess it can pass over,
/// and a pass stops at it as before (`behind_stop`). `profile`: the part's
/// segments, for the profile's z range under each bridge.
fn bridge_dips(
    points: &[[f64; 2]],
    profile: &[Seg],
    [fall, climb]: [f64; 2],
) -> (Vec<[f64; 2]>, Vec<Dip>) {
    let mirror =
        |pts: &[[f64; 2]]| -> Vec<[f64; 2]> { pts.iter().rev().map(|p| [-p[0], p[1]]).collect() };
    let foot = |p: [f64; 2]| nearest_z(profile, p);
    let (fallen, mut dips) = bridge_dip_falls(points, &foot, fall);
    let (back, climbs) = bridge_dip_falls(&mirror(&fallen), &|p| -foot([-p[0], p[1]]), climb);
    dips.extend(climbs.into_iter().map(|dip| Dip {
        path: [-dip.path[1], -dip.path[0]],
        left: [-dip.left[1], -dip.left[0]],
    }));
    (mirror(&back), dips)
}

/// `bridge_dips` for falls only: travel toward -z, falling steeper than
/// `limit` bridged where the falling line comes down on a rising stretch.
/// `foot`: the z of the profile's point under a path point.
fn bridge_dip_falls(
    points: &[[f64; 2]],
    foot: &dyn Fn([f64; 2]) -> f64,
    limit: f64,
) -> (Vec<[f64; 2]>, Vec<Dip>) {
    let n = points.len();
    let Some(&start) = points.first() else {
        return (vec![], vec![]);
    };
    let dir = [-limit.cos(), -limit.sin()];
    let cross = |x: [f64; 2], y: [f64; 2]| x[0] * y[1] - x[1] * y[0];
    let mut out = vec![start];
    let mut dips = vec![];
    let (mut cur, mut i) = (start, 0);
    while i + 1 < n {
        let q = points[i + 1];
        let (du, dv) = (cur[0] - q[0], q[1] - cur[1]);
        let len = du.hypot(dv);
        if len <= 1e-12 {
            i += 1;
            continue;
        }
        if dv < 0. && (-dv).atan2(du) > limit + 1e-9 {
            // Where the line falling at `limit` from `cur` first meets the
            // path again (beyond `cur`, on this chord or a later one).
            let mut hit: Option<(f64, usize, [f64; 2])> = None;
            for j in i..n - 1 {
                let (a, b) = (if j == i { cur } else { points[j] }, points[j + 1]);
                let e = [b[0] - a[0], b[1] - a[1]];
                let den = cross(dir, e);
                if den.abs() <= 1e-15 * e[0].hypot(e[1]) {
                    continue;
                }
                let w = [a[0] - cur[0], a[1] - cur[1]];
                let (k, s) = (cross(w, e) / den, cross(w, dir) / den);
                if k > 1e-9
                    && (-1e-12..=1. + 1e-12).contains(&s)
                    && hit.is_none_or(|(best, ..)| k < best)
                {
                    let s = s.clamp(0., 1.);
                    let at = if s == 1. {
                        b
                    } else {
                        [cur[0] + k * dir[0], cur[1] + k * dir[1]]
                    };
                    hit = Some((k, j, at));
                }
            }
            // A dip: the path comes back up to the line there.
            if let Some((_, j, at)) = hit
                && points[j + 1][1] > points[j][1]
            {
                let (from, to) = (foot(cur), foot(at));
                dips.push(Dip {
                    path: [at[0], cur[0]],
                    left: [from.min(to), from.max(to)],
                });
                if at != cur {
                    out.push(at);
                }
                cur = at;
                i = j;
                continue;
            }
        }
        out.push(q);
        cur = q;
        i += 1;
    }
    (out, dips)
}

/// One stretch of a finishing path (#458): a piece of the nose-centre
/// offset, or a bridge over profile the insert cannot follow.
#[derive(Clone, Copy, Debug)]
struct Stretch {
    seg: Seg,
    bridge: bool,
}

/// How steeply a direction of travel falls toward the chuck (-z), radians
/// from the axis: in (-pi, pi], above pi/2 where it turns back toward +z.
fn falling(t: [f64; 2]) -> f64 {
    (-t[1]).atan2(-t[0])
}

/// The piece of `seg` between parameters `s0` and `s1` (0 at its start, 1
/// at its end; an arc's by angle), with its ends `p0` and `p1` as given.
/// None: no length.
fn piece_of(seg: &Seg, (s0, p0): (f64, [f64; 2]), (s1, p1): (f64, [f64; 2])) -> Option<Seg> {
    let piece = match *seg {
        Seg::Line { .. } => Seg::Line { a: p0, b: p1 },
        Seg::Arc { c, sweep, .. } => Seg::Arc {
            a: p0,
            b: p1,
            c,
            sweep: sweep * (s1 - s0),
        },
    };
    (s1 > s0 && piece.length() > 1e-9).then_some(piece)
}

/// Where a path whose travel is toward -z first falls more steeply than
/// `limit`: the parameter and point, and whether the path is tangent to
/// the falling line there (an arc bending down, which leaves that line
/// and does not meet it again).
fn steep_from(seg: &Seg, limit: f64) -> Option<(f64, [f64; 2], bool)> {
    use std::f64::consts::PI;
    let steep = |phi: f64| phi > limit + 1e-9;
    let phi0 = falling(seg.tangent(false));
    if steep(phi0) {
        return Some((0., seg.start(), false));
    }
    let Seg::Arc { a, c, sweep, .. } = *seg else {
        return None;
    };
    // Along an arc the direction turns with its sweep: counter-clockwise
    // (bending toward the part, a convex corner) it falls more steeply
    // until it passes `limit`; clockwise, only past turning back (pi).
    let (s, tangent) = if sweep > 0. {
        if (limit + 1e-9 - phi0) / sweep >= 1. {
            return None;
        }
        (((limit - phi0) / sweep).max(0.), true)
    } else {
        let s = (phi0 + PI) / -sweep;
        if s >= 1. {
            return None;
        }
        (s, false)
    };
    if s == 0. {
        return Some((0., a, tangent));
    }
    let r = (a[0] - c[0]).hypot(a[1] - c[1]);
    let angle = (a[1] - c[1]).atan2(a[0] - c[0]) + sweep * s;
    Some((s, [c[0] + r * angle.cos(), c[1] + r * angle.sin()], tangent))
}

/// Where the ray from `p` along the unit direction `d` first meets `seg`
/// (beyond the ray's start, and past parameter `after` along the segment):
/// the segment's parameter there and the point.
fn ray_meets(p: [f64; 2], d: [f64; 2], seg: &Seg, after: f64) -> Option<(f64, [f64; 2])> {
    use std::f64::consts::TAU;
    let cross = |x: [f64; 2], y: [f64; 2]| x[0] * y[1] - x[1] * y[0];
    let sub = |x: [f64; 2], y: [f64; 2]| [x[0] - y[0], x[1] - y[1]];
    let ahead = |k: f64| k > 1e-9;
    match *seg {
        Seg::Line { a, b } => {
            let e = sub(b, a);
            let den = cross(d, e);
            let w = sub(a, p);
            if den.abs() <= 1e-15 * e[0].hypot(e[1]) {
                // Along the ray: it meets the segment at its start.
                let k = w[0] * d[0] + w[1] * d[1];
                return (cross(w, d).abs() <= 1e-12 && ahead(k) && after < 0.).then_some((0., a));
            }
            let (k, t) = (cross(w, e) / den, cross(w, d) / den);
            // (A meeting at a junction counts on both segments there.)
            (ahead(k) && t > after && (-1e-12..=1. + 1e-12).contains(&t)).then(|| {
                let t = t.clamp(0., 1.);
                let q = if t == 0. {
                    a
                } else if t == 1. {
                    b
                } else {
                    [p[0] + k * d[0], p[1] + k * d[1]]
                };
                (t, q)
            })
        }
        Seg::Arc { a, c, sweep, .. } => {
            let r = (a[0] - c[0]).hypot(a[1] - c[1]);
            let f = sub(p, c);
            let half = f[0] * d[0] + f[1] * d[1];
            let disc = half * half - (f[0] * f[0] + f[1] * f[1] - r * r);
            if disc < 0. {
                return None;
            }
            let a0 = (a[1] - c[1]).atan2(a[0] - c[0]);
            [-half - disc.sqrt(), -half + disc.sqrt()]
                .into_iter()
                .filter(|&k| ahead(k))
                .filter_map(|k| {
                    let q = [p[0] + k * d[0], p[1] + k * d[1]];
                    let rel = (q[1] - c[1]).atan2(q[0] - c[0]) - a0;
                    let turned = if sweep > 0. { rel } else { -rel }.rem_euclid(TAU);
                    // Just short of the start by rounding: the start.
                    let turned = if turned > TAU - 1e-12 { 0. } else { turned };
                    let s = turned / sweep.abs();
                    (s > after && s <= 1. + 1e-12).then_some((s.min(1.), q))
                })
                .min_by(|x, y| x.0.total_cmp(&y.0))
        }
    }
}

/// The finishing path with its travel toward -z bridged wherever it falls
/// more steeply than `limit` (#458): from where it first does, along the
/// line falling at `limit` to where the path comes up to that line again
/// (or, where it never does, to the path's last z). `window`: the z range
/// where the path is followed; a bridge wholly outside it is not made.
fn bridge_falls(path: &[Stretch], limit: f64, [lo, hi]: [f64; 2]) -> Vec<Stretch> {
    let n = path.len();
    let d = [-limit.cos(), -limit.sin()];
    let mut out = vec![];
    let mut i = 0;
    let mut rest = path.first().copied();
    while let Some(here) = rest {
        let next = |out: &mut Vec<Stretch>, i: &mut usize| {
            out.push(here);
            *i += 1;
            path.get(*i).copied()
        };
        let Some((s, p, tangent)) = steep_from(&here.seg, limit) else {
            rest = next(&mut out, &mut i);
            continue;
        };
        // Where the path comes up to the line again: on this segment past
        // `p` (an arc bending down only leaves its tangent), else on the
        // first later segment that meets it.
        let hit = (!tangent)
            .then(|| ray_meets(p, d, &here.seg, s).map(|(t, q)| (i, here, t, q)))
            .flatten()
            .or_else(|| {
                (i + 1..n).find_map(|j| {
                    ray_meets(p, d, &path[j].seg, -1.).map(|(t, q)| (j, path[j], t, q))
                })
            });
        let end = match hit {
            Some((.., q)) => q,
            None => {
                let last = path[n - 1].seg.end()[0];
                if limit.cos() > 1e-12 && last < p[0] {
                    let k = (p[0] - last) / limit.cos();
                    [p[0] + k * d[0], p[1] + k * d[1]]
                } else {
                    p
                }
            }
        };
        if p[0] < lo || end[0] > hi {
            // Wholly outside where the path is followed.
            rest = next(&mut out, &mut i);
            continue;
        }
        out.extend(
            piece_of(&here.seg, (0., here.seg.start()), (s, p)).map(|seg| Stretch {
                seg,
                bridge: here.bridge,
            }),
        );
        if end != p {
            out.push(Stretch {
                seg: Seg::Line { a: p, b: end },
                bridge: true,
            });
        }
        let Some((j, there, t, q)) = hit else {
            break;
        };
        i = j;
        rest = match piece_of(&there.seg, (t, q), (1., there.seg.end())) {
            Some(seg) => Some(Stretch {
                seg,
                bridge: there.bridge,
            }),
            None => {
                i += 1;
                path.get(i).copied()
            }
        };
    }
    out
}

/// A path turned end for end and mirrored across a plane of constant z:
/// its travel still toward -z, rises become falls. Its own inverse.
fn turned_round(path: &[Stretch]) -> Vec<Stretch> {
    let m = |p: [f64; 2]| [-p[0], p[1]];
    path.iter()
        .rev()
        .map(|s| Stretch {
            seg: match s.seg {
                Seg::Line { a, b } => Seg::Line { a: m(b), b: m(a) },
                Seg::Arc { a, b, c, sweep } => Seg::Arc {
                    a: m(b),
                    b: m(a),
                    c: m(c),
                    sweep,
                },
            },
            bridge: s.bridge,
        })
        .collect()
}

/// What an outside finishing path the insert can follow is (#458).
struct Reach {
    /// The path: the nose-centre offset where the insert follows it, and
    /// lines between where it cannot.
    path: Vec<Seg>,
    /// The profile's z ranges under the bridges, ascending, joined.
    left: Vec<[f64; 2]>,
}

/// The finishing path an outside insert can follow (#458): the nose-centre
/// offset `path` (at `d`, the nose radius and allowance, from the profile)
/// where it falls toward the chuck no more steeply than `fall` and rises no
/// more steeply than `climb` (from `follow_limit`), and elsewhere bridged
/// on the lowest path that does neither: from where the offset first falls
/// too steeply, along the line falling at `fall`, and to where it last
/// rises too steeply, along the line rising at `climb`, the two meeting
/// where they cross or each coming down on the offset where it meets them.
///
/// That bridge is exact, not a tolerance: across a straight profile at
/// those angles the nose is the insert's lowest point (`follow_limit`), so
/// the insert stands wholly on the far side of every such line through its
/// nose, a nose radius off. A nose centre above the lowest path below which
/// no such falling or rising line drawn from any point of the offset lies
/// keeps every point of the part outside the insert; that path is the
/// offset with its steep stretches replaced by those lines, and it never
/// passes below the offset. The move checks still check every move.
///
/// Nothing is changed when the insert follows the whole offset (the path
/// is the same segments). `window`: the z range where the path is followed;
/// the ranges reported are inside it.
fn finish_reach(path: Vec<Seg>, d: f64, [fall, climb]: [f64; 2], [lo, hi]: [f64; 2]) -> Reach {
    let stretches: Vec<Stretch> = path
        .iter()
        .map(|&seg| Stretch { seg, bridge: false })
        .collect();
    let fallen = bridge_falls(&stretches, fall, [lo, hi]);
    let both = turned_round(&bridge_falls(&turned_round(&fallen), climb, [-hi, -lo]));
    if both.len() == path.len() && both.iter().zip(&path).all(|(s, seg)| s.seg == *seg) {
        return Reach { path, left: vec![] };
    }
    // The profile point a point of the offset is from: back along the
    // outward normal (right of travel), by `d`.
    let foot = |p: [f64; 2], t: [f64; 2]| [p[0] - d * t[1], p[1] + d * t[0]];
    let mut left = vec![];
    let mut k = 0;
    while k < both.len() {
        if !both[k].bridge {
            k += 1;
            continue;
        }
        let first = k;
        while k < both.len() && both[k].bridge {
            k += 1;
        }
        let from = match first.checked_sub(1) {
            Some(before) => foot(both[first].seg.start(), both[before].seg.tangent(true)),
            None => foot(path[0].start(), path[0].tangent(false)),
        };
        let to = match both.get(k) {
            Some(after) => foot(after.seg.start(), after.seg.tangent(false)),
            None => {
                let last = path[path.len() - 1];
                foot(last.end(), last.tangent(true))
            }
        };
        left.push([from, to]);
    }
    // A path cut short at either end, where the insert follows none of
    // the rest and no line meets it: the rest is left too.
    let (start, end) = (path[0], path[path.len() - 1]);
    if let Some(first) = both
        .first()
        .filter(|s| !s.bridge && s.seg.start() != start.start())
    {
        left.push([
            foot(start.start(), start.tangent(false)),
            foot(first.seg.start(), first.seg.tangent(false)),
        ]);
    }
    if let Some(last) = both
        .last()
        .filter(|s| !s.bridge && s.seg.end() != end.end())
    {
        left.push([
            foot(last.seg.end(), last.seg.tangent(true)),
            foot(end.end(), end.tangent(true)),
        ]);
    }
    let left = left
        .into_iter()
        .map(|[from, to]| [from[0].min(to[0]).max(lo), from[0].max(to[0]).min(hi)])
        .filter(|range| range[1] - range[0] > 1e-9)
        .collect();
    Reach {
        path: both.into_iter().map(|s| s.seg).collect(),
        left: chucking::joined(left),
    }
}

/// How steeply a boring tool's nose centre can follow a bore toward the
/// chuck (#475), radians from the axis: [where the bore opens out toward the
/// chuck, where it closes in]. `follow_limit` with the bore's wall in the
/// place of an outside profile: the insert mirrored across the axis
/// direction (the wall lies toward +v of a boring tool), its outline as it
/// is and its body off the centre plane by the image the move checks take
/// of it in a bore, the radial one (u, hypot(v, y)), with the nose centre at
/// `least`, the least radius it has on the path. A body point's radial
/// image lies no further out with the nose centre at any larger radius (the
/// image's reach past the centre, hypot(c + v, y) - c, does not grow with
/// c), so these are the points the insert has toward the wall at most.
fn bore_follow_limits(tool: &ToolGeom, least: f64) -> [f64; 2] {
    let points = || {
        tool.insert.iter().flatten().map(|p| [p[0], -p[1]]).chain(
            tool.insert_body
                .iter()
                .flatten()
                .map(|p| [p[0], least - (least + p[1]).hypot(p[2])]),
        )
    };
    [
        follow_limit_of(tool.rn, points(), true),
        follow_limit_of(tool.rn, points(), false),
    ]
}

/// A bore's path mirrored across the axis direction (v to -v): the wall
/// below it, as an outside profile is below its path. Its own inverse.
fn across_the_axis(path: &[Seg]) -> Vec<Seg> {
    let m = |p: [f64; 2]| [p[0], -p[1]];
    path.iter()
        .map(|seg| match *seg {
            Seg::Line { a, b } => Seg::Line { a: m(a), b: m(b) },
            Seg::Arc { a, b, c, sweep } => Seg::Arc {
                a: m(a),
                b: m(b),
                c: m(c),
                sweep: -sweep,
            },
        })
        .collect()
}

/// The finishing path a boring insert can follow (#475): `finish_reach` of
/// the bore's nose-centre path with the wall in the place of an outside
/// profile (`across_the_axis`), at the angles of `bore_follow_limits`. Where
/// the bore opens out toward the chuck more steeply than the insert's
/// trailing side follows (a relief groove, an undercut), the path leaves
/// the wall along the steepest line it follows and comes back to the bore
/// where that line meets it; what lies under that line is left for another
/// tool. A bore the insert follows wholly keeps its path, segment for
/// segment.
fn bore_finish_reach(path: &[Seg], d: f64, limits: [f64; 2], window: [f64; 2]) -> Reach {
    let Reach { path, left } = finish_reach(across_the_axis(path), d, limits, window);
    Reach {
        path: across_the_axis(&path),
        left,
    }
}

/// Visit the moves of a bore finish up to its first arrival at z_end and
/// return the least nose-centre radius on those moves. Both insert reach
/// and the retract use that same geometry. A whole native arc can have its
/// least radius between its endpoints; a cut-off arc follows its chords.
fn follow_bore(
    id: &str,
    path: &[Seg],
    z_end: f64,
    sag: f64,
    tool: &ToolGeom,
    mut cut: impl FnMut(Seg) -> Result<(), String>,
) -> Result<f64, String> {
    let mut at = path
        .first()
        .ok_or_else(|| format!("{id}: the bore has no nose-centre path"))?
        .start();
    if at[0] < z_end {
        return Err(format!("{id}: z_end_mm is in front of the bore"));
    }
    let mut low = at[1];
    for seg in path {
        let start = seg.start();
        if at != start {
            cut(Seg::Line { a: at, b: start })?;
            low = low.min(start[1]);
        }
        if native_arc(tool, seg, sag) && seg_low(seg, 0) > z_end {
            cut(*seg)?;
            low = low.min(seg_low(seg, 1));
            at = seg.end();
            continue;
        }
        for w in chain(std::slice::from_ref(seg), sag).windows(2) {
            let (a, b) = (w[0], w[1]);
            let p = if b[0] < z_end {
                let t = (a[0] - z_end) / (a[0] - b[0]);
                [z_end, a[1] + t * (b[1] - a[1])]
            } else {
                b
            };
            if p != a {
                cut(Seg::Line { a, b: p })?;
            }
            low = low.min(p[1]);
            if b[0] <= z_end {
                return Ok(low);
            }
        }
        at = seg.end();
    }
    Ok(low)
}

/// The refusal of a roughing pass behind a front bound that cannot be
/// reached (#427): the move kernel refused the rapid down to the pass at
/// `v` (the nose centre's radius), a clearance in front of the bound `hi`
/// at z `begin`, for running into the stock or the part. A stock removal cycle reaches every pass from its
/// start position, in front of the material, along its clearance plane,
/// and leaves each pass the same way ("The tool then moves in rapid mode
/// to the Z-axis clearance plane": Haas lathe, "G71 O.D./I.D. Stock
/// Removal Cycle", Type I details, in Haas Lathe Programming Manual, Haas
/// Factory Outlet, rev. 12/2024, p. 32); it has no entry into stock that
/// stands in front of its passes (in Type II, "after each pass along the Z
/// axis, the tool will follow the path defined by PQ", the same page: it
/// feeds along the profile from a pass it has reached, never into the
/// stock ahead of one). So such a pass is refused, not entered at feed.
///
/// The cause is named when stock in front of the bound stands above the
/// nose's lowest point (`v - rn`): Err with what stands there, the part's
/// own radius there when that is above the pass too, and the fix.
/// Otherwise Ok: what the rapid touches is not in front of the bound, and
/// the move kernel refuses the rapid in its own words.
#[allow(clippy::too_many_arguments)]
fn front_bound_blocked(
    planner: &Planner,
    job: &TurningJob,
    id: &str,
    hi: f64,
    begin: f64,
    v: f64,
    rn: f64,
    allowance: f64,
) -> Result<(), String> {
    let low = v - rn;
    // The stock's cells in front of the bound (a cell across it counts)
    // whose possible material reaches above the nose: their z range and
    // highest outer radius.
    let mut standing: Option<([f64; 2], f64)> = None;
    for (i, c) in planner.stock.cells().iter().enumerate() {
        let [a, b] = planner.stock.bin(i);
        if b <= hi || !(c.outer.upper_mm > low && c.outer.upper_mm > c.inner.lower_mm) {
            continue;
        }
        let (a, top) = (a.max(hi), c.outer.upper_mm);
        standing = Some(match standing {
            None => ([a, b], top),
            Some(([lo, up], high)) => ([lo.min(a), up.max(b)], high.max(top)),
        });
    }
    let Some(([lo, up], high)) = standing else {
        return Ok(());
    };
    let head = format!(
        "{id}: the roughing pass at radius {v:.3} (the nose centre) behind z_from_mm {hi} cannot be reached: the stock in front of z_from_mm stands up to radius {high:.3} between z {lo} and z {up}, above that pass (its nose reaches down to radius {low:.3}). Each pass starts clearance_mm ({}) in front of z_from_mm, at z {begin}, and is reached by a rapid down to its level from in front of the material, as a stock removal cycle reaches its passes; that rapid would run into this stock",
        job.clearance_mm
    );
    // The part itself in front of the bound, with the allowance, above the
    // nose: no turning of that stretch from the front clears the way.
    let part = planner
        .part
        .radius_range(hi + job.tolerance_mm, f64::INFINITY)
        .map(|[_, top]| top);
    Err(match part {
        Some(top) if top + allowance > low => format!(
            "{head}, and the part itself stands there up to radius {top} ({:.3} with allowance_mm {allowance}): no axial pass from the front reaches behind it. Turn that stretch from the part's other end (a second chucking), or groove it (TurnGroove)",
            top + allowance
        ),
        _ => format!(
            "{head}. Rough the stretch in front of z {hi} first (a TurnRough with z_to_mm {hi} before this one), or give a z_from_mm where the stock in front is already turned down"
        ),
    })
}

/// Roughing pass levels from `from` toward `to`, each at most `step` from
/// the last, with a pass at every flat diameter of the path between them
/// (over z in `[z_lo, z_hi]`): each diameter is left at its allowance, not
/// up to a depth of cut above it.
fn pass_levels(
    points: &[[f64; 2]],
    [z_lo, z_hi]: [f64; 2],
    from: f64,
    to: f64,
    step: f64,
) -> Vec<f64> {
    let dir = if to < from { -1. } else { 1. };
    let ahead = |a: f64, b: f64| (b - a) * dir > 1e-6; // b strictly past a
    let mut flats: Vec<f64> = points
        .windows(2)
        .filter(|w| {
            (w[0][1] - w[1][1]).abs() < 1e-9
                && (w[0][0] - w[1][0]).abs() > 1e-6
                && w[0][0].max(w[1][0]) > z_lo
                && w[0][0].min(w[1][0]) < z_hi
        })
        .map(|w| w[0][1])
        .filter(|&v| ahead(from, v) && ahead(v, to))
        .collect();
    flats.sort_by(|a, b| ((a - b) * dir).total_cmp(&0.));
    let mut levels = vec![];
    let mut v = from;
    while ahead(v, to) {
        let mut next = v + dir * step;
        if !ahead(next, to) {
            next = to;
        }
        if let Some(&f) = flats.iter().find(|&&f| ahead(v, f) && ahead(f, next)) {
            next = f;
        }
        levels.push(next);
        v = next;
    }
    levels
}

/// The stock in hand (#468): the largest outer radius still standing over
/// z `z0` to `z1` (the smallest inner one, `inside` a bore), over the bins
/// that may hold material. None where none may.
fn standing(stock: &TurnStock, [z0, z1]: [f64; 2], inside: bool) -> Option<f64> {
    let radii = (0..stock.cells().len())
        .filter(|&i| {
            let [a, b] = stock.bin(i);
            let c = stock.cells()[i];
            b > z0 && a < z1 && c.outer.upper_mm > c.inner.lower_mm
        })
        .map(|i| {
            let c = stock.cells()[i];
            if inside {
                c.inner.lower_mm
            } else {
                c.outer.upper_mm
            }
        });
    let found = if inside {
        radii.fold(f64::INFINITY, f64::min)
    } else {
        radii.fold(f64::NEG_INFINITY, f64::max)
    };
    found.is_finite().then_some(found)
}

/// The stock in hand (#468): the frontmost z at which material may still
/// stand between radii `r0` and `r1`. None where none may.
fn standing_face(stock: &TurnStock, [r0, r1]: [f64; 2]) -> Option<f64> {
    let face = (0..stock.cells().len())
        .filter(|&i| {
            let c = stock.cells()[i];
            c.outer.upper_mm > c.inner.lower_mm && c.outer.upper_mm > r0 && c.inner.lower_mm < r1
        })
        .map(|i| stock.bin(i)[1])
        .fold(f64::NEG_INFINITY, f64::max);
    face.is_finite().then_some(face)
}

/// Which walls a blade's plunge cuts (#491): outside, the outer diameter
/// beside it; inside a bore, the bore beside it; a face groove, the front
/// face beside it.
#[derive(Clone, Copy, Debug, PartialEq)]
enum BladeWalls {
    Outside,
    Inside,
    Face,
}

/// How deep a blade's plunge is between the walls it cuts (#491): from its
/// tip at the bottom of the plunge (`tip`: a radius, or a z for a face
/// groove) to the highest stock standing over the blade's whole width
/// `span` (z, or r for a face groove) and in the bins touching it on both
/// sides, as `stock` holds it before the plunge, its possible bounds (the
/// conservative side). None where no stock stands there.
fn depth_between_walls(
    stock: &TurnStock,
    [lo, hi]: [f64; 2],
    tip: f64,
    walls: BladeWalls,
) -> Option<(f64, f64)> {
    let cells = stock.cells();
    let held = |i: usize| cells[i].outer.upper_mm > cells[i].inner.lower_mm;
    let wall = match walls {
        BladeWalls::Outside | BladeWalls::Inside => {
            let touching = (0..cells.len()).filter(|&i| {
                let [a, b] = stock.bin(i);
                held(i) && b >= lo && a <= hi
            });
            if walls == BladeWalls::Outside {
                touching
                    .map(|i| cells[i].outer.upper_mm)
                    .fold(f64::NEG_INFINITY, f64::max)
            } else {
                touching
                    .map(|i| cells[i].inner.lower_mm)
                    .fold(f64::INFINITY, f64::min)
            }
        }
        BladeWalls::Face => (0..cells.len())
            .filter(|&i| held(i) && cells[i].outer.upper_mm >= lo && cells[i].inner.lower_mm <= hi)
            .map(|i| stock.bin(i)[1])
            .fold(f64::NEG_INFINITY, f64::max),
    };
    if !wall.is_finite() {
        return None;
    }
    let depth = if walls == BladeWalls::Inside {
        tip - wall
    } else {
        wall - tip
    };
    Some((depth, wall))
}

/// A grooving or parting blade is held to its declared depth (#491): the
/// insert's `depth_mm` (`GrooveInsert`, `FaceGrooveInsert`) is how deep it
/// reaches below the walls it cuts, whatever holder outline is declared
/// behind it (camlib's rectangle for a blade is as wide as the blade, so it
/// follows the blade down its own groove and bounds nothing). Each plunge
/// `(span, tip)` is measured against the stock in hand before the
/// operation's first move, and one deeper than the blade is refused.
fn hold_blade_depth(
    stock: &TurnStock,
    id: &str,
    tool: &TurningTool,
    walls: BladeWalls,
    plunges: &[([f64; 2], f64)],
) -> Result<(), String> {
    let (super::tool::Insert::Groove { depth_mm, .. }
    | super::tool::Insert::FaceGroove { depth_mm, .. }) = tool.insert
    else {
        return Ok(());
    };
    for &(span, tip) in plunges {
        let Some((deep, wall)) = depth_between_walls(stock, span, tip, walls) else {
            continue;
        };
        if deep > depth_mm + 1e-9 {
            let (along, at) = match walls {
                BladeWalls::Face => ("r", format!("the face in hand stands at z {wall:.3}")),
                BladeWalls::Inside => ("z", format!("the bore in hand is radius {wall:.3}")),
                BladeWalls::Outside => {
                    ("z", format!("the stock in hand stands to radius {wall:.3}"))
                }
            };
            return Err(format!(
                "{id}: the blade would cut {deep:.3} mm deep between the walls beside it ({at} over {along} {:.3}..{:.3}, its tip goes to {tip:.3}), deeper than tool {:?} reaches: its insert's depth_mm is {depth_mm}; use a blade that reaches at least {deep:.3} mm, or cut less deep",
                span[0], span[1], tool.id
            ));
        }
    }
    Ok(())
}

/// Where a thread's deepest pass meets the stock in hand (#492), before the
/// thread is cut: over the thread's length `[z_end, z_start]`, the bins in
/// which stock may stand beyond the thread's root (outside: above
/// `major - depth`; inside a bore: below the major radius the passes cut
/// out to), by the stock's possible bounds. Returned: whether any does, the
/// stretches of the length where none does (ascending, joined, clipped to
/// the length), and the stock's furthest reach toward the thread over the
/// length (the largest outer radius outside, the least bore inside; None
/// where no stock stands at all).
fn thread_meets_stock(
    stock: &TurnStock,
    [z_end, z_start]: [f64; 2],
    root: f64,
    internal: bool,
) -> (bool, Vec<[f64; 2]>, Option<f64>) {
    let cells = stock.cells();
    let mut uncut: Vec<[f64; 2]> = vec![];
    let (mut meets, mut reach) = (false, None::<f64>);
    for (i, c) in cells.iter().enumerate() {
        let [a, b] = stock.bin(i);
        let (lo, hi) = (a.max(z_end), b.min(z_start));
        if hi <= lo {
            continue;
        }
        let held = c.outer.upper_mm > c.inner.lower_mm;
        let cut = held
            && if internal {
                c.inner.lower_mm < root
            } else {
                c.outer.upper_mm > root
            };
        if held {
            reach = Some(match (reach, internal) {
                (None, true) => c.inner.lower_mm,
                (None, false) => c.outer.upper_mm,
                (Some(r), true) => r.min(c.inner.lower_mm),
                (Some(r), false) => r.max(c.outer.upper_mm),
            });
        }
        if cut {
            meets = true;
        } else {
            match uncut.last_mut() {
                Some(last) if (last[1] - lo).abs() <= 1e-9 => last[1] = hi,
                _ => uncut.push([lo, hi]),
            }
        }
    }
    (meets, uncut, reach)
}

/// A rapid on trial (#468): planned if every check passes it, and
/// otherwise undone as if it had never been planned (false). The checks
/// are the rapid's own, unchanged.
fn rapid_if_clear(
    p: &mut Planner,
    geom: &ToolGeom,
    id: &str,
    to: [f64; 2],
    report: &mut TurnReport,
) -> Result<bool, String> {
    let (mark, kept) = (p.mark(), report.clone());
    match p.emit(geom, id, to, MoveKind::Rapid, None, report) {
        Ok(()) => Ok(true),
        Err(error) if error == CANCELLED => Err(error),
        Err(_) => {
            p.back_to(mark);
            *report = kept;
            Ok(false)
        }
    }
}

/// Before a radial plunge at `u` from `top` (where the tool is, clear of
/// the bar) to `bottom` (#468): a rapid toward the stock still standing
/// under the blade (z `z0` to `z1`), to one clearance short of it, so the
/// feed starts at the stock in hand and not at the bar it was cut from.
/// Returned: the nose-center radius the feed starts from (`top` where that
/// rapid is not clear, or nothing is gained) and the one the stock begins
/// at.
#[allow(clippy::too_many_arguments)]
fn down_to_stock(
    p: &mut Planner,
    geom: &ToolGeom,
    id: &str,
    u: f64,
    [top, bottom]: [f64; 2],
    over: [f64; 2],
    [rn, clearance]: [f64; 2],
    report: &mut TurnReport,
) -> Result<[f64; 2], String> {
    let inside = bottom > top;
    let Some(stands) = standing(&p.stock, over, inside) else {
        return Ok([top, top]);
    };
    let (surface, start) = if inside {
        let surface = (stands - rn).clamp(top, bottom);
        (surface, (surface - clearance).max(top))
    } else {
        let surface = (stands + rn).clamp(bottom, top);
        (surface, (surface + clearance).min(top))
    };
    if (start - top).abs() <= 1e-6 || !rapid_if_clear(p, geom, id, [u, start], report)? {
        return Ok([top, surface]);
    }
    Ok([start, surface])
}

/// A radial plunge of the nose center at `u` from `top` down to `bottom`,
/// in pecks (retracting half a peck after each, no further than `top`)
/// when `peck` is set. The pecks count from `surface`, where the stock in
/// hand begins (#468): the first one feeds through the clearance over it
/// and one peck in.
#[allow(clippy::too_many_arguments)]
fn plunge(
    p: &mut Planner,
    geom: &ToolGeom,
    id: &str,
    u: f64,
    [top, surface]: [f64; 2],
    bottom: f64,
    peck: Option<f64>,
    feed: Option<f64>,
    report: &mut TurnReport,
) -> Result<(), String> {
    // Toward the axis outside, away from it inside a bore.
    let s = if bottom < top { 1. } else { -1. };
    match peck {
        Some(step) if step > 0. => {
            let mut r = surface;
            if s * (r - bottom) <= 1e-9 {
                // Nothing stands over the bottom: one feed to it.
                return p.emit(geom, id, [u, bottom], MoveKind::Plunge, feed, report);
            }
            while s * (r - bottom) > 1e-9 {
                r = if s > 0. {
                    (r - step).max(bottom)
                } else {
                    (r + step).min(bottom)
                };
                p.emit(geom, id, [u, r], MoveKind::Plunge, feed, report)?;
                if r != bottom {
                    let back = r + s * step / 2.;
                    let back = if s > 0. { back.min(top) } else { back.max(top) };
                    p.emit(geom, id, [u, back], MoveKind::Retract, feed, report)?;
                }
            }
            Ok(())
        }
        Some(_) => Err(format!("{id}: peck_mm must be positive")),
        None => p.emit(geom, id, [u, bottom], MoveKind::Plunge, feed, report),
    }
}

/// The error a cancelled plan returns (nothing is returned with it).
pub const CANCELLED: &str = "turning plan cancelled; no result";

/// Plan a turning job. ``cancel`` is polled before every move and operation.
/// A turning plan built one operation at a time (the stream plans each
/// operation when it is reached). Every move is checked as it is planned and
/// carries the exact stock change it makes.
pub struct TurnSession<'a> {
    job: &'a TurningJob,
    planner: Planner<'a>,
    top: f64,
    z_start: f64,
    tol: f64,
    z_hi: f64,
    reports: Vec<TurnReport>,
    active: Option<String>,
    /// The tool the last change mounted, and the move id that change was
    /// planned at (a tool that made no move since leaves no position a
    /// receiver of the moves could measure the next change from).
    mounted: Option<(String, u64)>,
    feed_rev: Option<f64>,
    coolant: bool,
}

impl<'a> TurnSession<'a> {
    pub fn new(job: &'a TurningJob, cancel: &'a dyn CancelSignal) -> Result<Self, String> {
        if cancel.is_cancelled() {
            return Err(CANCELLED.into());
        }
        let stock = TurnStock::new(job.stock.clone())?;
        let tol = job.tolerance_mm;
        if !(1e-6..=0.05).contains(&tol) || !(job.clearance_mm.is_finite() && job.clearance_mm > 0.)
        {
            return Err("turning tolerance_mm must be 1e-6..0.05 and clearance_mm positive".into());
        }
        job.tool_change.validate(&job.tools, &job.operations)?;
        let [z_lo, z_hi] = job.part.z_range();
        // The part in front of the chuck face, unless a declared grip says
        // the jaws hold it over part of its own length (#418).
        if job.chuck_z_mm > z_lo && job.grip.is_none() {
            return Err(format!(
                "the part's chuck-side end (z {z_lo}) is behind the chuck face (z {}): the part must lie in front of the chuck face; a part the jaws hold over part of its own length (a second chucking) declares that grip (TurningJob.grip)",
                job.chuck_z_mm
            ));
        }
        // Along z the part lies within the stock (across it: `within_stock`,
        // below, once the stock's cells are there to compare with).
        if z_hi > job.stock.z_max_mm {
            return Err(format!(
                "the part's front face (z {z_hi}) is in front of the stock's end (z {}): the part must lie within the stock",
                job.stock.z_max_mm
            ));
        }
        if z_lo < job.stock.z_min_mm {
            return Err(format!(
                "the part's chuck-side end (z {z_lo}) is behind the stock's end (z {}): the part must lie within the stock",
                job.stock.z_min_mm
            ));
        }
        // Face grooves lie within the flat front face (the profile's points at
        // the face z, from the axis out).
        let face_radius = job
            .part
            .points
            .iter()
            .take_while(|p| p[1] == z_hi)
            .map(|p| p[0])
            .fold(0., f64::max);
        for g in &job.face_grooves {
            if ![g.inner_radius_mm, g.outer_radius_mm, g.bottom_z_mm]
                .iter()
                .all(|v| v.is_finite())
                || g.inner_radius_mm < 0.
                || g.outer_radius_mm <= g.inner_radius_mm
                || g.outer_radius_mm >= face_radius
                || g.bottom_z_mm >= z_hi
                || g.bottom_z_mm <= z_lo
            {
                return Err(format!(
                    "face groove {g:?} must lie within the flat front face (out to r {face_radius}), its bottom behind the face and inside the part"
                ));
            }
        }
        let planner = Planner {
            job,
            cancel,
            part: job.part.envelope(tol / 4.)?,
            bore: bore_envelope(job)?,
            stock,
            events: vec![Event::WorkOffset { number: 1 }],
            deltas: vec![],
            position: [job.initial_position_mm[1], job.initial_position_mm[0]],
            emitted: job.initial_position_mm,
            standing: false,
            asking: None,
            over: vec![],
            next_id: 1,
            guard: tol,
            last_cut: None,
            last_thread: None,
            spindle: Spin::Rpm(0.),
        };
        // A declared grip against the stock it closes on and the part.
        if let Some(grip) = &job.grip {
            grip.check(job, &planner.part, &planner.stock)?;
        }
        // The part within the stock across z too (#482). After the grip,
        // whose own refusals say more of a part larger than what the jaws
        // close on.
        super::chucking::within_stock(job, &planner.part, &planner.stock)?;
        Ok(Self {
            job,
            planner,
            top: job.stock.outer_radius_mm,
            z_start: job.stock.z_max_mm + job.clearance_mm,
            tol,
            z_hi,
            reports: vec![],
            active: None,
            mounted: None,
            feed_rev: None,
            coolant: false,
        })
    }

    /// Plan one operation (in job order), appending its events and moves.
    /// `next_tool`: the next operation's tool (None for the last). Before a
    /// different tool, this operation puts its tool away: spindle and coolant
    /// off, back to the start (turret) position, attributed to this operation.
    pub fn operation(&mut self, op: &TurnOperation, next_tool: Option<&str>) -> Result<(), String> {
        let job = self.job;
        let (top, z_start, tol, z_hi) = (self.top, self.z_start, self.tol, self.z_hi);
        let cancel = self.planner.cancel;
        let mut active = self.active.take();
        let mut feed_rev = self.feed_rev;
        let mut coolant = self.coolant;
        let planner = &mut self.planner;
        let reports = &mut self.reports;
        if cancel.is_cancelled() {
            return Err(CANCELLED.into());
        }
        chucking::in_front_of_jaws(op, job)?;
        let (id, tool_id, rpm, css) = match op {
            TurnOperation::Face {
                id,
                tool,
                rpm,
                surface_speed_m_min,
                ..
            }
            | TurnOperation::Rough {
                id,
                tool,
                rpm,
                surface_speed_m_min,
                ..
            }
            | TurnOperation::Groove {
                id,
                tool,
                rpm,
                surface_speed_m_min,
                ..
            }
            | TurnOperation::PartOff {
                id,
                tool,
                rpm,
                surface_speed_m_min,
                ..
            }
            | TurnOperation::Thread {
                id,
                tool,
                rpm,
                surface_speed_m_min,
                ..
            }
            | TurnOperation::Drill {
                id,
                tool,
                rpm,
                surface_speed_m_min,
                ..
            }
            | TurnOperation::FaceGroove {
                id,
                tool,
                rpm,
                surface_speed_m_min,
                ..
            }
            | TurnOperation::BoreRough {
                id,
                tool,
                rpm,
                surface_speed_m_min,
                ..
            }
            | TurnOperation::BoreFinish {
                id,
                tool,
                rpm,
                surface_speed_m_min,
                ..
            }
            | TurnOperation::Finish {
                id,
                tool,
                rpm,
                surface_speed_m_min,
                ..
            } => (id.clone(), tool.clone(), *rpm, *surface_speed_m_min),
        };
        // The op's feed per revolution (threading: its lead, at fixed rpm).
        let op_feed = match op {
            TurnOperation::Face { feed_mm_rev, .. }
            | TurnOperation::Rough { feed_mm_rev, .. }
            | TurnOperation::Groove { feed_mm_rev, .. }
            | TurnOperation::PartOff { feed_mm_rev, .. }
            | TurnOperation::Drill { feed_mm_rev, .. }
            | TurnOperation::FaceGroove { feed_mm_rev, .. }
            | TurnOperation::BoreRough { feed_mm_rev, .. }
            | TurnOperation::BoreFinish { feed_mm_rev, .. }
            | TurnOperation::Finish { feed_mm_rev, .. } => Some(*feed_mm_rev),
            TurnOperation::Thread { .. } => None,
        };
        if let Some(v) = css {
            // Numeric safety only: the spindle speed it asks for is capped by
            // the operation's rpm (the G50/G92 limit), and that by the
            // machine's declared top speed when posting (#429).
            if !(v.is_finite() && v > 0.) {
                return Err(format!(
                    "{id}: surface_speed_m_min {v} must be positive and finite"
                ));
            }
            if !job.feed_per_rev {
                return Err(format!(
                    "{id}: constant surface speed needs feeds per revolution (TurningJob.feed_per_rev): a feed per minute would change the chip load with the radius"
                ));
            }
            if matches!(
                op,
                TurnOperation::Thread { .. } | TurnOperation::Drill { .. }
            ) {
                return Err(format!(
                    "{id}: threading and drilling on the axis run at a fixed rpm (no surface_speed_m_min)"
                ));
            }
        }
        let setting = job
            .tools
            .iter()
            .find(|t| t.tool.id == tool_id)
            .ok_or_else(|| format!("{id}: tool {tool_id:?} is not in the job"))?;
        if !(rpm.is_finite() && rpm > 0.) {
            return Err(format!("{id}: rpm must be positive"));
        }
        let geom = planner.geometry(&setting.tool)?;
        let rn = geom.rn;
        if geom.axial != matches!(op, TurnOperation::FaceGroove { .. }) {
            return Err(format!(
                "{id}: face grooving needs a face grooving insert, which only face grooving uses"
            ));
        }
        // A boring tool on an outside operation (#493): named as that, not
        // as a missing bore.
        if geom.inner
            && let Some(work) = match op {
                TurnOperation::Face { .. } => Some("facing"),
                TurnOperation::Rough { .. } => Some("outside roughing"),
                TurnOperation::Finish { .. } => Some("outside finishing"),
                _ => None,
            }
        {
            return Err(format!(
                "{id}: {work} needs an outside tool (side outer), and {tool_id:?} is a boring tool (side inner) that cuts only inside a bore; choose an outside tool for it, or bore with TurnBoreRough / TurnBoreFinish"
            ));
        }
        let mut report = TurnReport {
            id: id.clone(),
            passes: 0,
            moves: 0,
            cut_length_mm: 0.,
            min_part_clearance_mm: f64::INFINITY,
            min_holder_clearance_mm: f64::INFINITY,
            max_model_hull_error_mm: setting
                .tool
                .body
                .as_ref()
                .and_then(|b| b.model.as_ref())
                .and_then(|m| m.max_hull_error_mm),
            left_for_another_setup_z_mm: vec![],
            left_for_another_tool_z_mm: vec![],
            thread_uncut_z_mm: vec![],
            exit_back_off: None,
        };
        if active.as_deref() != Some(tool_id.as_str()) {
            if active.is_some() {
                return Err(format!(
                    "{id}: the previous tool was not put away (plan each operation with the next one's tool)"
                ));
            }
            // Where the change leaves the new tool's controlled point,
            // measured from where the tool before it stopped (#416).
            let previous = self.mounted.as_ref().map(|(tool, _)| tool.as_str());
            if job.tool_change == TurnToolChange::CarriageKept
                && let Some((old, changed_at)) = &self.mounted
                && *changed_at == planner.next_id
            {
                return Err(format!(
                    "{id}: tool change to {tool_id:?} with the carriage kept: tool {old:?} made no move since its own change, so the position it leaves is not part of the run; remove the operation that makes no move"
                ));
            }
            let tip = job.tool_change.tip_after(
                &job.tools,
                job.initial_position_mm,
                &tool_id,
                planner.emitted,
                previous,
            )?;
            if previous.is_none()
                && (0..2).any(|k| (tip[k] - job.initial_position_mm[k]).abs() > tol)
            {
                // Only a change at a machine position places the first tool.
                return Err(format!(
                    "{id}: the setup starts at radius {}, z {} (initial_position_mm), but its first tool change leaves {tool_id:?} at radius {}, z {} (the machine_position tool change's position_mm plus the tool's carriage_to_tip_mm): start the setup there",
                    job.initial_position_mm[0], job.initial_position_mm[1], tip[0], tip[1]
                ));
            }
            planner.events.push(Event::ToolChange {
                tool: tool_id.clone(),
                number: setting.number,
                length_register: setting.offset,
                position_after_mm: [tip[0], 0., tip[1]],
            });
            // The new tool's nose center; its first move starts at the
            // stated point exactly.
            let old = planner.emitted;
            planner.position = [tip[1] - geom.tip[0], tip[0] - geom.tip[1]];
            planner.emitted = tip;
            if let (Some(bound), Some(previous)) = (job.tool_change.tip_within(), previous) {
                // The carriage kept within a stated bound (#421): the new
                // tool is somewhere in the box about where the old one
                // stopped, then rapids to the start. Checked over that
                // whole region, before any move (the tool standing at the
                // start is one of its poses).
                planner.regroup(&geom, &id, previous, old, bound, tip, &mut report)?;
            } else if job.tool_change.places_by_offset() {
                // The new tool is somewhere the old one never was: checked
                // where it stands, before any move.
                planner.stand(&geom, &id, &mut report).map_err(|error| {
                    format!(
                        "{error}: that is where the {} tool change leaves tool {tool_id:?} before it moves (its controlled point at radius {}, z {}); put the tool before it away where the change clears the work, or check the tools' carriage_to_tip_mm",
                        job.tool_change.name(),
                        tip[0],
                        tip[1]
                    )
                })?;
            }
            self.mounted = Some((tool_id.clone(), planner.next_id));
            active = Some(tool_id.clone());
        }
        // Spindle, feed mode and coolant only when they change.
        let spin = match css {
            Some(v) => Spin::Css(v, rpm),
            None => Spin::Rpm(rpm),
        };
        if planner.spindle != spin {
            planner.events.push(match spin {
                Spin::Css(m_min, max_rpm) => Event::SurfaceSpeed {
                    m_min,
                    max_rpm,
                    direction: SpindleDirection::Cw,
                },
                Spin::Rpm(rpm) => Event::Spindle {
                    rpm,
                    direction: SpindleDirection::Cw,
                },
            });
            planner.spindle = spin;
        }
        if job.feed_per_rev
            && let Some(f) = op_feed
            && feed_rev != Some(f)
            && f.is_finite()
            && f > 0.
        {
            planner.events.push(Event::FeedPerRev { mm_rev: f });
            feed_rev = Some(f);
        }
        if !coolant {
            planner.events.push(Event::Coolant {
                mode: Coolant::Flood,
            });
            coolant = true;
        }
        let safe_r = top + rn + job.clearance_mm;
        let feed_of = |f: f64| -> Result<Option<f64>, String> {
            if !(f.is_finite() && f > 0.) {
                return Err(format!("{id}: feed_mm_rev must be positive"));
            }
            Ok(Some(f))
        };
        // Approach: out to the safe radius, along to z_start.
        let approach =
            |p: &mut Planner, report: &mut TurnReport, target: [f64; 2]| -> Result<(), String> {
                let pos = p.position;
                p.emit(
                    &geom,
                    &id,
                    [pos[0], pos[1].max(safe_r)],
                    MoveKind::Rapid,
                    None,
                    report,
                )?;
                let pos = p.position;
                p.emit(
                    &geom,
                    &id,
                    [target[0], pos[1]],
                    MoveKind::Rapid,
                    None,
                    report,
                )?;
                p.emit(&geom, &id, target, MoveKind::Rapid, None, report)
            };
        match op {
            TurnOperation::Face {
                z_mm,
                stepdown_mm,
                feed_mm_rev,
                ..
            } => {
                let feed = feed_of(*feed_mm_rev)?;
                // Each fault named with its value and the limit (#478).
                if !(stepdown_mm.is_finite() && *stepdown_mm > 0.) {
                    return Err(format!(
                        "{id}: stepdown_mm {stepdown_mm} must be positive and finite"
                    ));
                }
                let stock_end = job.stock.z_max_mm;
                // A z_mm that is not a number is refused here too (before,
                // it passed this check).
                if z_mm.is_nan() || *z_mm >= stock_end {
                    return Err(format!(
                        "{id}: z_mm {z_mm} must be behind the stock's end (z {stock_end}): there is no stock to face at or in front of it"
                    ));
                }
                if *z_mm < z_hi - tol {
                    return Err(format!(
                        "{id}: z_mm {z_mm} is behind the part's front face (z {z_hi}): facing there would cut into the part"
                    ));
                }
                let mut z = job.stock.z_max_mm;
                while z > *z_mm + tol {
                    z = (z - stepdown_mm).max(*z_mm);
                    let u = z + rn;
                    approach(&mut *planner, &mut report, [u, safe_r])?;
                    planner.emit(&geom, &id, [u, 0.], MoveKind::Cut, feed, &mut report)?;
                    planner.emit(
                        &geom,
                        &id,
                        [u + job.clearance_mm, 0.],
                        MoveKind::Retract,
                        feed,
                        &mut report,
                    )?;
                    report.passes += 1;
                }
            }
            TurnOperation::Rough {
                depth_of_cut_mm,
                allowance_mm,
                feed_mm_rev,
                retract_mm,
                z_from_mm,
                z_to_mm,
                ..
            } => {
                let feed = feed_of(*feed_mm_rev)?;
                if !(depth_of_cut_mm.is_finite()
                    && *depth_of_cut_mm > 0.
                    && allowance_mm.is_finite()
                    && *allowance_mm >= 0.
                    && *retract_mm > 0.)
                {
                    return Err(format!(
                        "{id}: depth_of_cut_mm and retract_mm must be positive, allowance_mm not negative"
                    ));
                }
                // What the nose cannot enter (a groove narrower than it, a
                // step lower than it) the path passes over, and is reported
                // as left for another tool (#467).
                let super::profile::Reach { path, left: tight } =
                    job.part.reach(rn + allowance_mm)?;
                let points = chain(&path, tol / 4.);
                // Where the passes work (#418): between the operation's
                // bounds, at most to the clearance in front of the chuck.
                // With bounds or a grip, the rest of the profile is
                // reported as left for another operation or chucking.
                let window = chucking::window(&id, job, *z_from_mm, *z_to_mm)?;
                let z_end = window.lo;
                // The passes start beyond the stock end, or the clearance in
                // front of a front bound inside it.
                let begin = window
                    .hi
                    .map_or(z_start, |hi| z_start.min(hi + job.clearance_mm));
                // The path a pass can meet: all of it, or, with a front
                // bound, all of it behind where the passes start. A pass
                // runs from `begin`, so the path between the bound and
                // `begin` stops it as the path behind the bound does (#447:
                // the path was once clipped at the bound, and a pass below
                // a front larger than the window ran through it).
                let ahead = match window.hi {
                    Some(hi) => chucking::clip(&points, f64::NEG_INFINITY, hi.max(begin)),
                    None => vec![points.clone()],
                };
                // A pass is cut only where it enters the window: stopped at
                // or in front of the front bound it removes nothing there.
                let enter = window.hi.map_or(begin, |hi| hi.min(begin));
                let reach = |v: f64| {
                    ahead
                        .iter()
                        .filter_map(|piece| first_reach(piece, v, false))
                        .reduce(f64::max)
                        .map_or(z_end, |u| u.max(z_end))
                };
                let z_top = window.hi.map_or(z_hi, |hi| hi.min(z_hi));
                // The front face's offset is not a diameter to rough to.
                let lowest = if window.bounded {
                    // Cut at the window's ends: a diameter or taper crossing
                    // one counts where it crosses.
                    chucking::clip(&points, z_end, z_top)
                        .iter()
                        .flatten()
                        .map(|p| p[1])
                        .fold(f64::INFINITY, f64::min)
                } else {
                    points
                        .iter()
                        .filter(|p| p[0] >= z_end && p[0] <= z_hi)
                        .map(|p| p[1])
                        .fold(f64::INFINITY, f64::min)
                }
                .max(rn);
                if window.bounded && !lowest.is_finite() {
                    return Err(format!(
                        "{id}: no part of the profile lies between z {z_end} and z {z_top}, where this operation turns"
                    ));
                }
                // Behind a front larger than what follows (#450): how
                // steeply the tool follows the profile down and up.
                let limits = [follow_limit(&geom, true), follow_limit(&geom, false)];
                // The tops of the rises no pass gets over (for the report).
                let mut blocked: Vec<[f64; 2]> = vec![];
                // The path with its dips bridged (#463), made when a pass
                // first needs it, and the dips the passes went past.
                let mut bridged: Option<(Vec<[f64; 2]>, Vec<Dip>)> = None;
                let profile = job.part.segments()?;
                let mut left_dips: Vec<Dip> = vec![];
                let mut first = true;
                // From the stock in hand over the stretch (#468), not from
                // the bar: what an earlier operation turned down is not
                // passed over again level by level.
                let stands = standing(&planner.stock, [z_end, z_top], false)
                    .map_or(top, |stands| stands.min(top));
                for v_pass in pass_levels(
                    &points,
                    [z_end, z_top],
                    stands + rn,
                    lowest,
                    *depth_of_cut_mm,
                ) {
                    let stop = reach(v_pass);
                    // Type II (#450): behind the rise that stops the axial
                    // cut, along the profile over it and down to the pass.
                    // On the one piece of path the pass meets; it goes on
                    // only from a stop behind where it starts.
                    // Where the path down is stopped by a dip the insert
                    // cannot follow (a groove behind the front, #463), the
                    // pass descends along the path with the dip bridged.
                    // Only then: a pass the path never stops is planned as
                    // before.
                    let goes_on = stop < begin - tol;
                    let mut plain = match ahead.as_slice() {
                        [piece] => behind_stop(piece, v_pass, z_end, limits),
                        _ => Behind::default(),
                    };
                    // The pass over the bridged path, and the dips it goes
                    // past, where it takes that path.
                    let mut over: Option<(Behind, Vec<Dip>)> = None;
                    if let [piece] = ahead.as_slice()
                        && plain.blocked.is_some()
                    {
                        let (path, dips) =
                            bridged.get_or_insert_with(|| bridge_dips(piece, &profile, limits));
                        let bridged_pass = behind_stop(path, v_pass, z_end, limits);
                        // Taken only where it brings the pass down to its
                        // level behind a dip: a bridge the pass rides
                        // without coming down behind it (a groove in a
                        // collar the pass is below) gains nothing, and the
                        // pass is left as it was. Where the pass ends on
                        // the wall the bridge comes down on (a shoulder
                        // facing the front, #466), its end and the
                        // bridge's are the same z computed two ways: equal
                        // within rounding.
                        let reached = bridged_pass
                            .moves
                            .iter()
                            .filter(|p| (p[1] - v_pass).abs() <= 1e-9)
                            .map(|p| p[0])
                            .fold(f64::INFINITY, f64::min);
                        let past_stop = |dip: &&Dip| dip.path[1] <= stop;
                        if dips
                            .iter()
                            .filter(past_stop)
                            .any(|dip| dip.path[0] >= reached - 1e-9)
                        {
                            // The dips the pass goes past.
                            let deepest = bridged_pass
                                .moves
                                .iter()
                                .map(|p| p[0])
                                .fold(f64::INFINITY, f64::min);
                            let crossed = dips
                                .iter()
                                .filter(past_stop)
                                .filter(|dip| dip.path[0] >= deepest)
                                .copied()
                                .collect();
                            over = Some((bridged_pass, crossed));
                        }
                    }
                    if !goes_on {
                        plain.moves.clear();
                        if let Some((pass, crossed)) = &mut over {
                            pass.moves.clear();
                            crossed.clear();
                        }
                    }
                    // The pass along `behind`: down to its level beyond the
                    // stock end, along it to its stop, on behind it, and
                    // back out to where the passes start.
                    let cut = |planner: &mut Planner,
                               report: &mut TurnReport,
                               behind: &Behind,
                               first: &mut bool|
                     -> Result<(), String> {
                        // How far toward the chuck the pass gets.
                        let deepest = behind.moves.iter().map(|p| p[0]).fold(stop, f64::min);
                        if deepest >= enter - tol {
                            return Ok(());
                        }
                        let descent = if *first {
                            *first = false;
                            approach(&mut *planner, report, [begin, v_pass])
                        } else {
                            // Beyond the stock end: straight down to the pass.
                            planner.emit(&geom, &id, [begin, v_pass], MoveKind::Rapid, None, report)
                        };
                        if let Err(error) = descent {
                            // A pass behind a front bound inside the stock is
                            // reached as every pass is: by a rapid down to its
                            // level a clearance in front of the bound. Where
                            // what stands in front of the bound is not turned
                            // down below the pass, the move kernel refuses that
                            // rapid (#427). Refused by name instead, when that
                            // is the cause: the descent is the move refused
                            // (the tool stands at the clearance plane, z
                            // `begin`) and stock in front of the bound stands
                            // above the pass's nose. Nothing of the operation
                            // has left the planner (an operation is planned
                            // whole before its first move is sent), and the
                            // check itself is the kernel's, unchanged.
                            if let Some(hi) = window.hi
                                && planner.position[0] == begin
                            {
                                front_bound_blocked(
                                    planner,
                                    job,
                                    &id,
                                    hi,
                                    begin,
                                    v_pass,
                                    rn,
                                    *allowance_mm,
                                )?;
                            }
                            return Err(error);
                        }
                        planner.emit(&geom, &id, [stop, v_pass], MoveKind::Cut, feed, report)?;
                        for &to in &behind.moves {
                            planner.emit(&geom, &id, to, MoveKind::Cut, feed, report)?;
                        }
                        let end = planner.position;
                        planner.emit(
                            &geom,
                            &id,
                            [end[0] + retract_mm, end[1] + retract_mm],
                            MoveKind::Retract,
                            feed,
                            report,
                        )?;
                        let pos = planner.position;
                        if !behind.moves.is_empty() {
                            // Behind the rise: out to the safe radius over it
                            // before going back to where the passes start.
                            planner.emit(
                                &geom,
                                &id,
                                [pos[0], pos[1].max(safe_r)],
                                MoveKind::Rapid,
                                None,
                                report,
                            )?;
                        }
                        let pos = planner.position;
                        planner.emit(&geom, &id, [begin, pos[1]], MoveKind::Rapid, None, report)?;
                        report.passes += 1;
                        Ok(())
                    };
                    // A pass that cuts nothing is not made (#468): one
                    // stopped in front of the faced end, or over what an
                    // earlier operation turned down. Planned, and undone
                    // where it left the stock as it was.
                    let cut = |planner: &mut Planner,
                               report: &mut TurnReport,
                               behind: &Behind,
                               first: &mut bool|
                     -> Result<(), String> {
                        let (mark, kept, was_first) = (planner.mark(), report.clone(), *first);
                        cut(planner, report, behind, first)?;
                        if planner.stock.cells() == mark.stock.cells() {
                            planner.back_to(mark);
                            *report = kept;
                            *first = was_first;
                        }
                        Ok(())
                    };
                    // The bridged pass is planned only where every one of
                    // its moves passes the move checks as it is (#466). Where
                    // one is refused, the pass is undone and planned on the
                    // plain path, exactly as before #463: what the bridge
                    // would have reached stays reported as left for another
                    // tool (`blocked`), and nothing reaches the program but
                    // checked moves. (Behind a front-facing shoulder, a
                    // pass coming down the bridge at the insert's trailing
                    // angle could start along its level with the
                    // worst-case insert body under its trailing side
                    // inside the stock the descent left, as the stock
                    // model holds it.)
                    let (behind, crossed) = match over {
                        Some((pass, crossed)) if !pass.moves.is_empty() => {
                            let (mark, kept, was_first) = (planner.mark(), report.clone(), first);
                            match cut(&mut *planner, &mut report, &pass, &mut first) {
                                Ok(()) => (pass, crossed),
                                Err(error) if error == CANCELLED => return Err(error),
                                Err(_) => {
                                    planner.back_to(mark);
                                    report = kept;
                                    first = was_first;
                                    cut(&mut *planner, &mut report, &plain, &mut first)?;
                                    (plain, vec![])
                                }
                            }
                        }
                        Some((pass, crossed)) => {
                            cut(&mut *planner, &mut report, &pass, &mut first)?;
                            (pass, crossed)
                        }
                        None => {
                            cut(&mut *planner, &mut report, &plain, &mut first)?;
                            (plain, vec![])
                        }
                    };
                    blocked.extend(behind.blocked);
                    left_dips.extend(crossed);
                }
                // Left for another operation or chucking (bounded only):
                // the profile outside the window.
                report.left_for_another_setup_z_mm = window.left.clone();
                // Left for another tool (#458): in the window, what lies
                // behind a rise no pass gets over (#447, #450), below its
                // top. Another chucking would not reach it either: a
                // sharper insert or a grooving tool does. And the profile
                // under each dip a pass went past on its bridge (#463).
                report.left_for_another_tool_z_mm = chucking::joined(
                    blocked
                        .iter()
                        .flat_map(|&peak| {
                            // The stretches are the nose centre's: it
                            // leaves the peak's level up to a nose (and
                            // the allowance) behind the profile's corner
                            // the fall begins at, and is back at it as far
                            // in front of the corner a rise ends at. The
                            // report is of the profile: each end is put on
                            // that corner, where there is one.
                            let d = rn + allowance_mm;
                            let corner = move |z: f64, ahead: f64| {
                                job.part
                                    .points
                                    .iter()
                                    .filter(|p| p[0] >= peak[1] - d - tol)
                                    .map(|p| p[1])
                                    .filter(|c| {
                                        let off = (c - z) * ahead;
                                        (-1e-9..=d + tol).contains(&off)
                                    })
                                    .min_by(|a, b| (a - z).abs().total_cmp(&(b - z).abs()))
                                    .unwrap_or(z)
                            };
                            chucking::behind_peak(
                                &points,
                                [z_end, z_top],
                                peak,
                                tol,
                                job.part.z_range(),
                            )
                            .into_iter()
                            .map(move |[end, start]| {
                                [corner(end, -1.).max(z_end), corner(start, 1.).min(z_top)]
                            })
                        })
                        .chain(
                            left_dips
                                .iter()
                                .map(|dip| dip.left)
                                .chain(tight)
                                .filter_map(|left| {
                                    let range = [left[0].max(z_end), left[1].min(z_top)];
                                    (range[1] - range[0] > 1e-9).then_some(range)
                                }),
                        )
                        .collect(),
                );
            }
            TurnOperation::Groove {
                z_from_mm,
                z_to_mm,
                bottom_radius_mm,
                peck_mm,
                overlap_mm,
                feed_mm_rev,
                ..
            } => {
                let feed = feed_of(*feed_mm_rev)?;
                let width = geom.blade.abs() + 2. * rn;
                let (z_lo, z_hi) = (z_from_mm.min(*z_to_mm), z_from_mm.max(*z_to_mm));
                if !geom.groove
                    || z_hi - z_lo < width - tol
                    || !(*overlap_mm >= 0. && *overlap_mm < width)
                {
                    return Err(format!(
                        "{id}: grooving needs a grooving insert no wider than the groove ({width:.3} mm) and an overlap below its width"
                    ));
                }
                // Leading-corner nose centers: the first plunge against the
                // -z wall, the last against the +z wall.
                let first = z_lo + rn;
                let last = z_hi - rn - geom.blade.abs();
                // A groove one blade wide within the tolerance: one plunge,
                // centred (at most tol/2 off either wall). Otherwise a
                // rounding-sized span would add a pass a hair from the
                // first, a zero-length move (#101).
                let (first, last, n) = if last - first <= tol {
                    let middle = (first + last) / 2.;
                    (middle, middle, 0)
                } else {
                    (
                        first,
                        last,
                        ((last - first) / (width - overlap_mm)).ceil() as usize,
                    )
                };
                // Inside a bore (an internal groove) the plunges go outward
                // from a radius clear of the open hole, which the tool enters
                // and leaves along the axis.
                let inner = geom.inner;
                let (bottom, clear) = if inner {
                    if geom.drill.is_some() {
                        return Err(format!("{id}: grooving needs a grooving insert"));
                    }
                    // The hole the tool enters through: the smallest certain
                    // inner radius over the bins in front of the groove that
                    // may still hold material. A bin with none (its outer
                    // bound at or below its inner one, e.g. faced off) is
                    // open space and limits nothing (#102).
                    let open = (0..planner.stock.cells().len())
                        .filter(|&i| {
                            let [a, b] = planner.stock.bin(i);
                            let c = planner.stock.cells()[i];
                            b > z_lo
                                && a < job.stock.z_max_mm
                                && c.outer.upper_mm > c.inner.lower_mm
                        })
                        .map(|i| planner.stock.cells()[i].inner.lower_mm)
                        .fold(f64::INFINITY, f64::min);
                    let clear = open - rn - job.clearance_mm.min((open - rn) / 2.);
                    if !clear.is_finite() || clear <= 0. || *bottom_radius_mm <= open {
                        return Err(format!(
                            "{id}: an internal groove needs an open hole in front of it and its bottom outside that hole"
                        ));
                    }
                    (bottom_radius_mm - rn, clear)
                } else {
                    (bottom_radius_mm + rn, safe_r)
                };
                // Every plunge within the blade's declared depth (#491),
                // before the first move: the blade spans its two noses'
                // centres (the leading one at z) and a nose radius beyond,
                // and its tip reaches the groove's bottom.
                let plunges: Vec<([f64; 2], f64)> = (0..=n)
                    .map(|k| {
                        let z = if n == 0 {
                            first
                        } else {
                            first + (last - first) * k as f64 / n as f64
                        };
                        ([z - rn, z + geom.blade.abs() + rn], *bottom_radius_mm)
                    })
                    .collect();
                let walls = if inner {
                    BladeWalls::Inside
                } else {
                    BladeWalls::Outside
                };
                hold_blade_depth(&planner.stock, &id, &setting.tool, walls, &plunges)?;
                for k in 0..=n {
                    let z = if n == 0 {
                        first
                    } else {
                        first + (last - first) * k as f64 / n as f64
                    };
                    let u = if geom.blade < 0. {
                        z + geom.blade.abs()
                    } else {
                        z
                    };
                    if k == 0 && inner {
                        approach(&mut *planner, &mut report, [z_start, clear])?;
                        planner.emit(&geom, &id, [u, clear], MoveKind::Rapid, None, &mut report)?;
                    } else if k == 0 {
                        approach(&mut *planner, &mut report, [u, clear])?;
                    } else {
                        planner.emit(&geom, &id, [u, clear], MoveKind::Rapid, None, &mut report)?;
                    }
                    // The feed starts at the stock in hand under the blade
                    // (#468), not at the bar.
                    let from = down_to_stock(
                        &mut *planner,
                        &geom,
                        &id,
                        u,
                        [clear, bottom],
                        [z - rn, z + geom.blade.abs() + rn],
                        [rn, job.clearance_mm],
                        &mut report,
                    )?;
                    plunge(
                        &mut *planner,
                        &geom,
                        &id,
                        u,
                        from,
                        bottom,
                        *peck_mm,
                        feed,
                        &mut report,
                    )?;
                    planner.emit(&geom, &id, [u, clear], MoveKind::Rapid, None, &mut report)?;
                    report.passes += 1;
                }
                if inner {
                    planner.emit(
                        &geom,
                        &id,
                        [z_start, clear],
                        MoveKind::Rapid,
                        None,
                        &mut report,
                    )?;
                }
            }
            TurnOperation::Thread {
                z_start_mm,
                z_end_mm,
                major_radius_mm,
                pitch_mm,
                depth_mm,
                passes,
                infeed_angle_deg,
                spring_passes,
                ..
            } => {
                let numbers = [
                    *z_start_mm,
                    *z_end_mm,
                    *major_radius_mm,
                    *pitch_mm,
                    *depth_mm,
                    *infeed_angle_deg,
                ];
                if !numbers.iter().all(|v| v.is_finite())
                    || *pitch_mm <= 0.
                    || *depth_mm <= 0.
                    || *depth_mm >= *major_radius_mm
                    || *passes == 0
                    || *passes > 200
                    || z_end_mm >= z_start_mm
                    || !(0. ..=45.).contains(infeed_angle_deg)
                    || !matches!(setting.tool.insert, super::tool::Insert::Thread { .. })
                {
                    return Err(format!(
                        "{id}: threading needs a threading insert, z_end < z_start, a positive pitch, depth below the major radius, 1..200 passes and an infeed angle 0..45"
                    ));
                }
                // The infeed within the thread's flank (#490): radial (0),
                // along the flank (half the insert's profile angle) or
                // between, as the modified flank infeed threading-insert
                // makers recommend, 1 to 5 degrees less than the flank
                // (ISCAR, "General Thread" technical information sheet,
                // "Infeed Methods": radial, flank, modified flank 1-5
                // degrees, alternating flank; iscar.com eCatalog
                // INFO/GENERAL THREAD.pdf, one page). Steeper than the
                // flank, each pass's trailing flank stands outside the
                // finished form (behind the last pass by more than the
                // depth still to cut times the flank's tangent) and cuts
                // the thread away there.
                if let super::tool::Insert::Thread {
                    profile_angle_deg, ..
                } = setting.tool.insert
                    && *infeed_angle_deg > profile_angle_deg / 2.
                {
                    return Err(format!(
                        "{id}: infeed_angle_deg {infeed_angle_deg} is steeper than the thread's flank, half the insert's {profile_angle_deg} degree profile ({} degrees): every pass but the last would cut outside the finished thread form; infeed radially (0), along the flank ({}) or 1 to 5 degrees less than the flank (modified flank infeed, the usual choice)",
                        profile_angle_deg / 2.,
                        profile_angle_deg / 2.
                    ));
                }
                let internal = geom.inner;
                let root = major_radius_mm - depth_mm;
                // The thread must cut the work (#492): its deepest pass
                // (outside the root, inside the major radius) against the
                // stock in hand over its length, before any move. One that
                // meets no stock is refused; the stretches it does not
                // meet are reported.
                let (meets, uncut, reach) = thread_meets_stock(
                    &planner.stock,
                    [*z_end_mm, *z_start_mm],
                    if internal { *major_radius_mm } else { root },
                    internal,
                );
                if !meets {
                    let stands = match (reach, internal) {
                        (None, _) => "no stock stands there".to_string(),
                        (Some(r), false) => {
                            format!("the stock in hand there is at most diameter {:.3}", 2. * r)
                        }
                        (Some(r), true) => format!(
                            "the bore in hand there is already diameter {:.3} or larger",
                            2. * r
                        ),
                    };
                    let (deepest, fix) = if internal {
                        (
                            *major_radius_mm,
                            "bore to the thread's minor diameter first, or correct major_radius_mm",
                        )
                    } else {
                        (
                            root,
                            "turn the diameter to the thread's major diameter first, or correct major_radius_mm",
                        )
                    };
                    return Err(format!(
                        "{id}: the thread never touches the work: its major diameter is {:.3} and its deepest pass reaches diameter {:.3}, but over z {z_end_mm:.3}..{z_start_mm:.3} {stands}; {fix}",
                        2. * major_radius_mm,
                        2. * deepest
                    ));
                }
                report.thread_uncut_z_mm = uncut;
                let (part, bore) = (planner.part.clone(), planner.bore.clone());
                let (relieved_part, relieved_bore) = thread_relief(
                    op,
                    &setting.tool,
                    internal,
                    &planner.part,
                    planner.bore.as_ref(),
                )?;
                planner.part = relieved_part;
                planner.bore = relieved_bore;
                let feed = Some(*pitch_mm);
                let start = z_start_mm + 2. * pitch_mm + rn;
                // Outside: back out past the crests. Inside: in toward the
                // axis past the crests (the minor radius).
                let out = if internal {
                    (major_radius_mm - depth_mm - rn - job.clearance_mm.min(*depth_mm)).max(rn)
                } else {
                    major_radius_mm + rn + job.clearance_mm
                };
                let total = *passes + *spring_passes;
                for k in 1..=total {
                    let depth = depth_mm * ((k.min(*passes)) as f64 / *passes as f64).sqrt();
                    let shift = depth * infeed_angle_deg.to_radians().tan();
                    let v = if internal {
                        root + depth - rn
                    } else {
                        major_radius_mm - depth + rn
                    };
                    if k == 1 {
                        approach(&mut *planner, &mut report, [start + shift, out])?;
                    } else {
                        planner.emit(
                            &geom,
                            &id,
                            [start + shift, out],
                            MoveKind::Rapid,
                            None,
                            &mut report,
                        )?;
                    }
                    planner.emit(
                        &geom,
                        &id,
                        [start + shift, v],
                        MoveKind::Rapid,
                        None,
                        &mut report,
                    )?;
                    planner.emit(
                        &geom,
                        &id,
                        [z_end_mm + shift, v],
                        MoveKind::Thread,
                        feed,
                        &mut report,
                    )?;
                    planner.emit(
                        &geom,
                        &id,
                        [z_end_mm + shift, out],
                        MoveKind::Rapid,
                        None,
                        &mut report,
                    )?;
                    report.passes += 1;
                }
                if internal {
                    // Out of the bore along the axis, inside the crests.
                    let pos = planner.position;
                    planner.emit(
                        &geom,
                        &id,
                        [start, pos[1]],
                        MoveKind::Rapid,
                        None,
                        &mut report,
                    )?;
                }
                planner.part = part;
                planner.bore = bore;
            }
            TurnOperation::BoreRough {
                depth_of_cut_mm,
                allowance_mm,
                z_end_mm,
                feed_mm_rev,
                retract_mm,
                ..
            } => {
                let feed = feed_of(*feed_mm_rev)?;
                let bore = job.bore.as_ref().ok_or_else(|| {
                    format!("{id}: boring needs the part's bore (TurningJob.bore)")
                })?;
                if !geom.inner
                    || geom.drill.is_some()
                    || !(*depth_of_cut_mm > 0. && *allowance_mm >= 0. && *retract_mm > 0.)
                {
                    return Err(format!(
                        "{id}: inside roughing needs a boring tool (side inner), a positive depth of cut and retract, allowance not negative"
                    ));
                }
                // What of the bore the nose cannot enter the path passes
                // over, and is reported as left for another tool (#467).
                let reach = bore.bore_reach(rn + allowance_mm)?;
                report.left_for_another_tool_z_mm = reach.left;
                let points = chain(&reach.path, tol / 4.);
                let front = job.part.z_range()[1];
                // The hole already open: the least certain bore over the
                // length to rough.
                let open = (0..planner.stock.cells().len())
                    .filter(|&i| {
                        let [a, b] = planner.stock.bin(i);
                        b > *z_end_mm && a < front
                    })
                    .map(|i| planner.stock.cells()[i].inner.lower_mm)
                    .fold(f64::INFINITY, f64::min);
                if !open.is_finite() || open <= rn {
                    return Err(format!("{id}: no open hole to bore (drill it first)"));
                }
                let target = points
                    .iter()
                    .filter(|p| p[0] >= *z_end_mm && p[0] <= front)
                    .map(|p| p[1])
                    .fold(f64::NEG_INFINITY, f64::max);
                // The first z, moving in from the front, where the bore
                // allows the nose center no further out than v.
                let stop =
                    |v: f64| first_reach(&points, v, true).map_or(*z_end_mm, |u| u.max(*z_end_mm));
                let mut first = true;
                for v in pass_levels(
                    &points,
                    [*z_end_mm, front],
                    open - rn,
                    target,
                    *depth_of_cut_mm,
                ) {
                    let end = stop(v);
                    // Blocked at the bore's mouth: that level is only inside
                    // a groove further in, which axial passes cannot reach.
                    if end >= z_start - tol || end >= points[0][0] - tol {
                        continue;
                    }
                    if first {
                        approach(&mut *planner, &mut report, [z_start, v])?;
                        first = false;
                    } else {
                        planner.emit(
                            &geom,
                            &id,
                            [z_start, v],
                            MoveKind::Rapid,
                            None,
                            &mut report,
                        )?;
                    }
                    planner.emit(&geom, &id, [end, v], MoveKind::Cut, feed, &mut report)?;
                    planner.emit(
                        &geom,
                        &id,
                        [end + retract_mm, v - retract_mm],
                        MoveKind::Retract,
                        feed,
                        &mut report,
                    )?;
                    planner.emit(
                        &geom,
                        &id,
                        [z_start, v - retract_mm],
                        MoveKind::Rapid,
                        None,
                        &mut report,
                    )?;
                    report.passes += 1;
                }
            }
            TurnOperation::BoreFinish {
                allowance_mm,
                z_end_mm,
                feed_mm_rev,
                compensation,
                ..
            } => {
                let feed = feed_of(*feed_mm_rev)?;
                let bore = job.bore.as_ref().ok_or_else(|| {
                    format!("{id}: boring needs the part's bore (TurningJob.bore)")
                })?;
                if !geom.inner || geom.drill.is_some() {
                    return Err(format!(
                        "{id}: inside finishing needs a boring tool (side inner)"
                    ));
                }
                if *compensation == crate::contour::Compensation::Control {
                    return Err(format!(
                        "{id}: compensation=\"control\" is planned for thermal cutting only (ThermalCut): use \"computer\" or \"wear\""
                    ));
                }
                // What of the bore the nose cannot enter the path passes
                // over, and is reported as left for another tool (#467).
                let super::profile::Reach { path, left } = bore.bore_reach(rn + allowance_mm)?;
                // Where the insert cannot follow the bore (#475: a relief
                // groove, an undercut opening toward the chuck): bridged at
                // the steepest angles it follows, as the outside finish is
                // (#458), and the bore under the bridge reported as left
                // for another tool. A bore it follows wholly is unchanged.
                // The nose centre's least radius on the path as far as it
                // is followed (to z_end).
                let least = follow_bore(&id, &path, *z_end_mm, tol / 4., &geom, |_| Ok(()))?;
                let reach = bore_finish_reach(
                    &path,
                    rn + allowance_mm,
                    bore_follow_limits(&geom, least),
                    [*z_end_mm, f64::INFINITY],
                );
                let finish = |planner: &mut Planner<'_>,
                              report: &mut TurnReport,
                              path: &[Seg]|
                 -> Result<(), String> {
                    if path.is_empty() {
                        return Err(format!(
                            "{id}: the insert can follow none of the bore's nose-centre path: check the insert's angles against the bore"
                        ));
                    }
                    let first = path[0].start();
                    approach(planner, report, [z_start, first[1]])?;
                    // Wear compensation: inside, the tool is on the left of the
                    // path cutting toward the chuck (G41).
                    let wear = *compensation == crate::contour::Compensation::Wear;
                    if wear {
                        planner.events.push(Event::CutterCompensation {
                            side: CompensationSide::Left,
                            plane: crate::motion::Plane::Xz,
                            amount_mm: None,
                        });
                    }
                    planner.emit(&geom, &id, first, MoveKind::Plunge, feed, report)?;
                    let low =
                        follow_bore(&id, path, *z_end_mm, tol / 4., &geom, |seg| match seg {
                            Seg::Line { b, .. } => {
                                planner.emit(&geom, &id, b, MoveKind::Cut, feed, report)
                            }
                            Seg::Arc { b, c, sweep, .. } => planner.emit_arc(
                                &geom,
                                &id,
                                c,
                                sweep,
                                b,
                                MoveKind::Cut,
                                feed,
                                report,
                            ),
                        })?;
                    let pos = planner.position;
                    if wear {
                        planner.events.push(Event::CutterCompensation {
                            side: CompensationSide::Off,
                            plane: crate::motion::Plane::Xz,
                            amount_mm: None,
                        });
                    }
                    // Off the wall by the clearance, toward the axis, and
                    // out along the axis at that radius. Where the bar has
                    // less room than that in the bore (its far side would
                    // meet the opposite wall, #493), it backs off to the
                    // middle of the room it has instead: the largest
                    // back-off the move checks admit for the exit and the
                    // way out, halved. Every move is still checked.
                    let exit = |d: f64| {
                        let back = (low - d).max(0.);
                        [[pos[0] + (pos[1] - back), back], [z_start, back]]
                    };
                    let clear = |planner: &mut Planner<'_>, d: f64| -> Result<bool, String> {
                        let mut scratch = report.clone();
                        match planner.stand_over(&geom, &id, &exit(d), &mut scratch) {
                            Ok(()) => Ok(true),
                            Err(error) if error == CANCELLED => Err(error),
                            Err(_) => Ok(false),
                        }
                    };
                    let mut off = job.clearance_mm;
                    if !clear(planner, off)? {
                        let (mut lo, mut hi, mut room) = (0., off, None);
                        for _ in 0..40 {
                            let mid = 0.5 * (lo + hi);
                            if clear(planner, mid)? {
                                room = Some(mid);
                                lo = mid;
                            } else {
                                hi = mid;
                            }
                        }
                        // No room worth backing off into: the clearance's
                        // exit, refused by the move checks in their words.
                        if let Some(room) = room
                            && 0.5 * room > tol
                        {
                            off = 0.5 * room;
                            report.exit_back_off = Some(ExitBackOff {
                                back_off_mm: off,
                                clearance_mm: job.clearance_mm,
                                room_mm: room,
                                reason: format!(
                                    "the bar has {room:.3} mm of room toward the axis in the bore here, less than the clearance ({} mm): the exit backs off to the middle of it",
                                    job.clearance_mm
                                ),
                            });
                        }
                    }
                    let back = (low - off).max(0.);
                    // At 45 degrees toward the axis and the front, off the wall
                    // and any step or bottom the cut ended at.
                    planner.emit(
                        &geom,
                        &id,
                        [pos[0] + (pos[1] - back), back],
                        MoveKind::Retract,
                        feed,
                        report,
                    )?;
                    planner.emit(&geom, &id, [z_start, back], MoveKind::Rapid, None, report)?;
                    Ok(())
                };
                // The angular bound includes the insert's reach at the
                // smallest bore radius. On a tilted seat the original path
                // can clear at the actual radius. Keep it whenever the move
                // kernel verifies it, including the approach and retract.
                let mut left: Vec<_> = left
                    .into_iter()
                    .filter_map(|[lo, hi]| {
                        let lo = lo.max(*z_end_mm);
                        (hi > lo).then_some([lo, hi])
                    })
                    .collect();
                if reach.path == path {
                    finish(planner, &mut report, &path)?;
                } else {
                    let mark = planner.mark();
                    let before = report.clone();
                    match finish(planner, &mut report, &path) {
                        Ok(()) => {}
                        Err(error) if error == CANCELLED => return Err(error),
                        Err(_) => {
                            planner.back_to(mark);
                            report = before;
                            finish(planner, &mut report, &reach.path)?;
                            left.extend(reach.left);
                        }
                    }
                }
                report.left_for_another_tool_z_mm = chucking::joined(left);
                report.passes += 1;
            }
            TurnOperation::FaceGroove {
                inner_radius_mm,
                outer_radius_mm,
                bottom_z_mm,
                peck_mm,
                overlap_mm,
                feed_mm_rev,
                ..
            } => {
                let feed = feed_of(*feed_mm_rev)?;
                let groove = FaceGroove {
                    inner_radius_mm: *inner_radius_mm,
                    outer_radius_mm: *outer_radius_mm,
                    bottom_z_mm: *bottom_z_mm,
                };
                if !job.face_grooves.contains(&groove) {
                    return Err(format!(
                        "{id}: declare the groove in TurningJob.face_grooves (the part's own geometry the blade is checked against)"
                    ));
                }
                // A blade curved to follow a groove serves its maker's
                // diameter range only (its body is checked as following it).
                if let Some([lo, hi]) = setting
                    .tool
                    .body
                    .as_ref()
                    .and_then(|b| b.insert.as_ref())
                    .and_then(|b| b.curved_for_diameter_mm)
                    && (2. * inner_radius_mm < lo - tol || 2. * outer_radius_mm > hi + tol)
                {
                    return Err(format!(
                        "{id}: the groove (diameters {:.3}..{:.3} mm) is outside the curved blade's range {lo}..{hi} mm",
                        2. * inner_radius_mm,
                        2. * outer_radius_mm
                    ));
                }
                let width = geom.blade + 2. * rn;
                let span = outer_radius_mm - inner_radius_mm;
                if span < width - tol || !(*overlap_mm >= 0. && *overlap_mm < width) {
                    return Err(format!(
                        "{id}: the face grooving insert ({width:.3} mm) must fit the groove ({span:.3} mm) and overlap below its width"
                    ));
                }
                let face = job.part.z_range()[1];
                // Inner-corner nose centers across the groove, plunging from
                // in front of the face to the bottom.
                let first = inner_radius_mm + rn;
                let last = outer_radius_mm - rn - geom.blade;
                // A groove one blade wide within the tolerance: one plunge,
                // centred (at most tol/2 off either wall). Otherwise a
                // rounding-sized span would add a pass a hair from the
                // first, a zero-length move (#101).
                let (first, last, n) = if last - first <= tol {
                    let middle = (first + last) / 2.;
                    (middle, middle, 0)
                } else {
                    (
                        first,
                        last,
                        ((last - first) / (width - overlap_mm)).ceil() as usize,
                    )
                };
                let bottom = bottom_z_mm + rn;
                // Every plunge within the blade's declared depth (#491),
                // before the first move: from the face in hand beside the
                // blade (its two noses' centres at v and v + blade, and a
                // nose radius beyond) to its tip at the groove's bottom.
                let plunges: Vec<([f64; 2], f64)> = (0..=n)
                    .map(|k| {
                        let v = if n == 0 {
                            first
                        } else {
                            first + (last - first) * k as f64 / n as f64
                        };
                        ([v - rn, v + geom.blade + rn], *bottom_z_mm)
                    })
                    .collect();
                hold_blade_depth(
                    &planner.stock,
                    &id,
                    &setting.tool,
                    BladeWalls::Face,
                    &plunges,
                )?;
                let entry = face.max(job.stock.z_max_mm) + rn + job.clearance_mm;
                for k in 0..=n {
                    let v = if n == 0 {
                        first
                    } else {
                        first + (last - first) * k as f64 / n as f64
                    };
                    if k == 0 {
                        approach(&mut *planner, &mut report, [entry, v])?;
                    } else {
                        planner.emit(&geom, &id, [entry, v], MoveKind::Rapid, None, &mut report)?;
                    }
                    // The feed starts at the face in hand under the blade
                    // (#468: the bar's end may have been faced off), one
                    // clearance in front of it where a rapid there is
                    // clear, and the pecks count from that face.
                    let surface = standing_face(&planner.stock, [v - rn, v + geom.blade + rn])
                        .map_or(entry, |face| (face + rn).clamp(bottom, entry));
                    let start = (surface + job.clearance_mm).min(entry);
                    let entry_k = if start < entry - 1e-6
                        && rapid_if_clear(&mut *planner, &geom, &id, [start, v], &mut report)?
                    {
                        start
                    } else {
                        entry
                    };
                    match peck_mm {
                        Some(step) if *step > 0. => {
                            let mut u = surface;
                            if u <= bottom + 1e-9 {
                                // Nothing stands over the bottom.
                                planner.emit(
                                    &geom,
                                    &id,
                                    [bottom, v],
                                    MoveKind::Plunge,
                                    feed,
                                    &mut report,
                                )?;
                            }
                            while u > bottom + 1e-9 {
                                u = (u - step).max(bottom);
                                planner.emit(
                                    &geom,
                                    &id,
                                    [u, v],
                                    MoveKind::Plunge,
                                    feed,
                                    &mut report,
                                )?;
                                if u > bottom {
                                    let back = (u + step / 2.).min(entry_k);
                                    planner.emit(
                                        &geom,
                                        &id,
                                        [back, v],
                                        MoveKind::Retract,
                                        feed,
                                        &mut report,
                                    )?;
                                }
                            }
                        }
                        Some(_) => return Err(format!("{id}: peck_mm must be positive")),
                        None => planner.emit(
                            &geom,
                            &id,
                            [bottom, v],
                            MoveKind::Plunge,
                            feed,
                            &mut report,
                        )?,
                    }
                    planner.emit(&geom, &id, [entry, v], MoveKind::Rapid, None, &mut report)?;
                    report.passes += 1;
                }
            }
            TurnOperation::Drill {
                depth_z_mm,
                peck_mm,
                feed_mm_rev,
                ..
            } => {
                let feed = feed_of(*feed_mm_rev)?;
                if geom.drill.is_none()
                    || !depth_z_mm.is_finite()
                    || *depth_z_mm >= job.stock.z_max_mm
                {
                    return Err(format!(
                        "{id}: drilling needs a drill tool and a depth below the stock's end"
                    ));
                }
                // On the axis, from in front of the stock, out the same way.
                approach(&mut *planner, &mut report, [z_start, 0.])?;
                match peck_mm {
                    Some(step) if *step > 0. => {
                        let mut z = z_start;
                        // The face in hand on the axis (#468), not the
                        // bar's end before it was faced.
                        let face = standing_face(&planner.stock, [0., 1e-9])
                            .map_or(job.stock.z_max_mm, |face| face.min(job.stock.z_max_mm));
                        while z > depth_z_mm + tol {
                            let to = (z.min(face) - step).max(*depth_z_mm);
                            planner.emit(
                                &geom,
                                &id,
                                [to, 0.],
                                MoveKind::Plunge,
                                feed,
                                &mut report,
                            )?;
                            planner.emit(
                                &geom,
                                &id,
                                [z_start, 0.],
                                MoveKind::Rapid,
                                None,
                                &mut report,
                            )?;
                            if to > depth_z_mm + tol {
                                // Back in to just above the last depth.
                                planner.emit(
                                    &geom,
                                    &id,
                                    [to + job.clearance_mm.min(*step) / 2., 0.],
                                    MoveKind::Rapid,
                                    None,
                                    &mut report,
                                )?;
                            }
                            z = to;
                        }
                    }
                    Some(_) => return Err(format!("{id}: peck_mm must be positive")),
                    None => {
                        planner.emit(
                            &geom,
                            &id,
                            [*depth_z_mm, 0.],
                            MoveKind::Plunge,
                            feed,
                            &mut report,
                        )?;
                        planner.emit(
                            &geom,
                            &id,
                            [z_start, 0.],
                            MoveKind::Rapid,
                            None,
                            &mut report,
                        )?;
                    }
                }
                report.passes += 1;
            }
            TurnOperation::PartOff {
                z_mm,
                peck_mm,
                feed_mm_rev,
                ..
            } => {
                let feed = feed_of(*feed_mm_rev)?;
                if !geom.groove || geom.inner {
                    return Err(format!(
                        "{id}: parting off needs an outside grooving insert"
                    ));
                }
                // The blade's +z side on the part's back face.
                let u = if geom.blade > 0. {
                    z_mm - rn - geom.blade
                } else {
                    z_mm - rn
                };
                // Within the blade's declared depth (#491), before the
                // first move: from the walls beside it to its tip, a nose
                // radius past the axis.
                let span = [u.min(u + geom.blade) - rn, u.max(u + geom.blade) + rn];
                hold_blade_depth(
                    &planner.stock,
                    &id,
                    &setting.tool,
                    BladeWalls::Outside,
                    &[(span, -rn)],
                )?;
                approach(&mut *planner, &mut report, [u, safe_r])?;
                // The feed starts at the stock in hand under the blade
                // (#468), not at the bar.
                let from = down_to_stock(
                    &mut *planner,
                    &geom,
                    &id,
                    u,
                    [safe_r, 0.],
                    [u - rn, u + geom.blade.abs() + rn],
                    [rn, job.clearance_mm],
                    &mut report,
                )?;
                plunge(
                    &mut *planner,
                    &geom,
                    &id,
                    u,
                    from,
                    0.,
                    *peck_mm,
                    feed,
                    &mut report,
                )?;
                planner.emit(&geom, &id, [u, safe_r], MoveKind::Rapid, None, &mut report)?;
                report.passes += 1;
            }
            TurnOperation::Finish {
                allowance_mm,
                feed_mm_rev,
                compensation,
                z_from_mm,
                z_to_mm,
                ..
            } => {
                if *compensation == crate::contour::Compensation::Control {
                    return Err(format!(
                        "{id}: compensation=\"control\" is planned for thermal cutting only (ThermalCut): use \"computer\" or \"wear\""
                    ));
                }
                let feed = feed_of(*feed_mm_rev)?;
                // What the nose cannot enter the path passes over, and is
                // reported as left for another tool (#467).
                let super::profile::Reach { path, left: tight } =
                    job.part.reach(rn + allowance_mm)?;
                // Where the path is followed (#418): between the operation's
                // bounds, at most to the clearance in front of the chuck.
                // With bounds or a grip the path is cut exactly there, and
                // the rest of the profile is reported as left for another
                // operation or chucking.
                let window = chucking::window(&id, job, *z_from_mm, *z_to_mm)?;
                report.left_for_another_setup_z_mm = window.left.clone();
                let in_window = |left: [f64; 2]| {
                    let range = [
                        left[0].max(window.lo),
                        left[1].min(window.hi.unwrap_or(f64::INFINITY)),
                    ];
                    (range[1] - range[0] > 1e-9).then_some(range)
                };
                report.left_for_another_tool_z_mm =
                    tight.iter().copied().filter_map(in_window).collect();
                // Where the insert cannot follow the path (#458): bridged at
                // the steepest angles it follows, as roughing goes over a
                // rise (#450), and the profile under the bridge reported as
                // left for another tool. A path it follows wholly is
                // unchanged.
                let path = if geom.inner || geom.axial || geom.drill.is_some() {
                    path
                } else {
                    let reach = finish_reach(
                        path,
                        rn + allowance_mm,
                        [follow_limit(&geom, true), follow_limit(&geom, false)],
                        [window.lo, window.hi.unwrap_or(f64::INFINITY)],
                    );
                    report.left_for_another_tool_z_mm = chucking::joined(
                        reach
                            .left
                            .into_iter()
                            .chain(std::mem::take(&mut report.left_for_another_tool_z_mm))
                            .collect(),
                    );
                    reach.path
                };
                if path.is_empty() {
                    return Err(format!(
                        "{id}: the insert can follow none of the profile's nose-centre path: check the insert's angles against the profile"
                    ));
                }
                let limit = window.lo;
                let begin = path[0].start();
                let (first, moves) = if window.bounded {
                    chucking::follow(
                        &path,
                        &window,
                        |seg| chain(std::slice::from_ref(seg), tol / 4.),
                        |seg| native_arc(&geom, seg, tol / 4.),
                    )
                    .map_err(|e| format!("{id}: {e}"))?
                } else {
                    // Along the path to the clearance in front of the chuck.
                    // An arc of the path (a fillet, a ball end, the nose
                    // rolling round a corner) wholly in front of it is one
                    // arc move (G2/G3, #14); any other as its chords.
                    let mut moves = vec![];
                    // Where the tool is as the path is followed (a point
                    // it is already at is passed over before the limit is
                    // looked at, as it always was).
                    let mut at = begin;
                    'path: for seg in &path {
                        if let Seg::Arc { a, b, c, sweep } = *seg
                            && native_arc(&geom, seg, tol / 4.)
                            && seg_low(seg, 0) >= limit
                        {
                            moves.push(Piece::To(a));
                            moves.push(Piece::Arc { c, sweep, b });
                            at = b;
                            continue;
                        }
                        for p in chain(std::slice::from_ref(seg), tol / 4.) {
                            if p == at {
                                continue;
                            }
                            if p[0] < limit {
                                break 'path;
                            }
                            moves.push(Piece::To(p));
                            at = p;
                        }
                    }
                    (begin, moves)
                };
                if first == begin {
                    approach(&mut *planner, &mut report, [z_start, first[1]])?;
                } else {
                    // From a front bound inside the profile: in over the
                    // path's point there, radially from the safe radius.
                    approach(&mut *planner, &mut report, [first[0], safe_r])?;
                }
                // Wear compensation: on over the straight entry, the tool on
                // the right of the path outside (G42, cutting toward the
                // chuck), off over the retract.
                let wear = *compensation == crate::contour::Compensation::Wear;
                if wear {
                    planner.events.push(Event::CutterCompensation {
                        side: CompensationSide::Right,
                        plane: crate::motion::Plane::Xz,
                        amount_mm: None,
                    });
                }
                planner.emit(&geom, &id, first, MoveKind::Plunge, feed, &mut report)?;
                // A point where the tool already is makes no move.
                for piece in moves {
                    match piece {
                        Piece::To(p) => {
                            planner.emit(&geom, &id, p, MoveKind::Cut, feed, &mut report)?;
                        }
                        Piece::Arc { c, sweep, b } => {
                            planner.emit_arc(
                                &geom,
                                &id,
                                c,
                                sweep,
                                b,
                                MoveKind::Cut,
                                feed,
                                &mut report,
                            )?;
                        }
                    }
                }
                let pos = planner.position;
                if wear {
                    planner.events.push(Event::CutterCompensation {
                        side: CompensationSide::Off,
                        plane: crate::motion::Plane::Xz,
                        amount_mm: None,
                    });
                }
                // Off the work along X at feed: one clearance, or, where the
                // path ends against stock still standing (the wall roughing
                // leaves at `z_to_mm` or at the chuck clearance when the bar
                // is well over the finished diameter, #425), on up that wall
                // to the safe radius every approach uses, above the whole
                // stock. A finishing path leaves the work in its own last
                // block, at feed, and only then rapids away: the control
                // executes the contour's ending (Q) block and after it the
                // rapid back to the start position, and that ending block is
                // the one block of the contour whose X may pass the start
                // position's (Haas lathe, "G70 Finishing Cycle (Group 00)"
                // and "G71 O.D./I.D. Stock Removal Cycle (Group 00)", in
                // Haas Lathe Programming Manual, Haas Factory Outlet, rev.
                // 12/2024, pp. 30-32).
                // The move is a cut for every check (it may skim the wall)
                // and one feed block in the program. Whether stock stands
                // there is the rapid's own test, asked of the pose one
                // clearance out: where a rapid from it would be refused,
                // the feed goes on; everywhere else the exit is what it
                // always was.
                let out = pos[1] + job.clearance_mm;
                let out = if planner.beside_stock(&geom, &id, [pos[0], out], &report) {
                    out.max(safe_r)
                } else {
                    out
                };
                planner.emit(
                    &geom,
                    &id,
                    [pos[0], out],
                    MoveKind::Retract,
                    feed,
                    &mut report,
                )?;
                report.passes += 1;
            }
        }
        reports.push(report);
        self.active = active;
        self.feed_rev = feed_rev;
        self.coolant = coolant;
        if next_tool.is_some_and(|t| t != op.tool()) {
            self.put_away(op.id())?;
        }
        Ok(())
    }

    /// Spindle and coolant off, the active tool back to the start position
    /// (rapids, outward first), ready for a tool change.
    fn put_away(&mut self, id: &str) -> Result<(), String> {
        let job = self.job;
        let Some(active) = self.active.take() else {
            return Ok(());
        };
        let planner = &mut self.planner;
        planner.events.push(Event::Spindle {
            rpm: 0.,
            direction: SpindleDirection::Cw,
        });
        planner.spindle = Spin::Rpm(0.);
        // Coolant off for the change, on again with the new tool (the change
        // itself stops it on many lathes, e.g. CNC12's).
        if self.coolant {
            planner.events.push(Event::Coolant { mode: Coolant::Off });
            self.coolant = false;
        }
        let old = job
            .tools
            .iter()
            .find(|t| t.tool.id == active)
            .ok_or("active tool missing")?;
        let geom = planner.geometry(&old.tool)?;
        // The old tool's controlled point to where it is put away (the
        // start position; its own change position with machine_position).
        let park = job
            .tool_change
            .park(&job.tools, job.initial_position_mm, &active)?;
        let home = [park[1] - geom.tip[0], park[0] - geom.tip[1]];
        let mut tmp = self
            .reports
            .last()
            .cloned()
            .ok_or("no operation to attribute")?;
        let safe = [planner.position[0], home[1].max(planner.position[1])];
        planner.emit(&geom, id, safe, MoveKind::Rapid, None, &mut tmp)?;
        planner.emit(&geom, id, home, MoveKind::Rapid, None, &mut tmp)?;
        Ok(())
    }

    /// After the last operation: back to the start position, coolant and
    /// spindle off (attributed to the last operation).
    pub fn finish(&mut self) -> Result<(), String> {
        // Home and stop.
        let last = self
            .reports
            .last()
            .map(|r| r.id.clone())
            .unwrap_or_default();
        let planner = &mut self.planner;
        let job = self.job;
        if let Some(active) = &self.active {
            let t = &job
                .tools
                .iter()
                .find(|t| &t.tool.id == active)
                .unwrap()
                .tool;
            let geom = planner.geometry(t)?;
            let park = job
                .tool_change
                .park(&job.tools, job.initial_position_mm, active)?;
            let home = [park[1] - geom.tip[0], park[0] - geom.tip[1]];
            let mut tmp = self.reports.last().cloned().unwrap();
            let pos = planner.position;
            planner.emit(
                &geom,
                &last,
                [pos[0], home[1].max(pos[1])],
                MoveKind::Rapid,
                None,
                &mut tmp,
            )?;
            planner.emit(&geom, &last, home, MoveKind::Rapid, None, &mut tmp)?;
        }
        planner.events.push(Event::Coolant { mode: Coolant::Off });
        planner.events.push(Event::Spindle {
            rpm: 0.,
            direction: SpindleDirection::Cw,
        });

        Ok(())
    }

    /// Events (motions included) planned since the last call.
    pub fn take_events(&mut self) -> Vec<Event> {
        std::mem::take(&mut self.planner.events)
    }

    /// The stock change of every move planned since the last call, in order.
    pub fn take_deltas(&mut self) -> Vec<TurnDelta> {
        std::mem::take(&mut self.planner.deltas)
    }

    pub fn stock(&self) -> &TurnStock {
        &self.planner.stock
    }

    pub fn reports(&self) -> &[TurnReport] {
        &self.reports
    }

    pub fn tools(&self) -> Vec<ToolAssembly> {
        self.job.tools.iter().map(|t| proxy(&t.tool)).collect()
    }
}

/// The part and bore a thread operation's moves are checked against: the
/// thread is cut into the profile's diameter over its length, and past its
/// end the leading flank reaches depth x tan(half angle) plus the nose
/// radius (the run-out, which must be free of shoulders); inside, its roots
/// open the bore out to the major radius. The planner and the replay of a
/// posted program use this one definition, so they agree on every thread
/// move (#100). Other operations: the part and bore unchanged.
fn thread_relief(
    op: &TurnOperation,
    tool: &TurningTool,
    internal: bool,
    part: &Envelope,
    bore: Option<&Envelope>,
) -> Result<(Envelope, Option<Envelope>), String> {
    let TurnOperation::Thread {
        id,
        z_start_mm,
        z_end_mm,
        major_radius_mm,
        depth_mm,
        ..
    } = op
    else {
        return Ok((part.clone(), bore.cloned()));
    };
    let half = match tool.insert {
        super::tool::Insert::Thread {
            profile_angle_deg, ..
        } => profile_angle_deg / 2.,
        _ => 0.,
    };
    let runout = depth_mm * half.to_radians().tan() + tool.nose_radius_mm;
    if internal {
        let b = bore.ok_or_else(|| {
            format!("{id}: an internal thread needs the part's bore (TurningJob.bore)")
        })?;
        Ok((
            part.clone(),
            Some(b.raised(z_end_mm - runout, *z_start_mm, *major_radius_mm)),
        ))
    } else {
        Ok((
            part.carved(z_end_mm - runout, *z_start_mm, major_radius_mm - depth_mm),
            bore.cloned(),
        ))
    }
}

/// How a replay's refusal of a `CarriageKeptWithin` tool change (#424)
/// says it is the posted program's: `posted.PostedRun` looks for these
/// words to add the setup's start position and the output resolution,
/// which only it knows. Change both together.
pub const REGROUP_READ_BACK: &str = "the tool change as the posted program was read back";

/// Replays given lathe moves (a posted program read back) on the setup's
/// stock with the planner's own move kernel: each move is checked exactly as
/// a planned one (insert against the part, bore and chuck, holder and rapids
/// against the stock) and yields the stock change it makes.
pub struct TurnReplay {
    job: TurningJob,
    part: Option<Envelope>,
    bore: Option<Envelope>,
    stock: Option<TurnStock>,
    last_cut: Option<([f64; 2], [f64; 2])>,
    last_thread: Option<[f64; 2]>,
    /// Each tool's geometry, built when its first move is replayed and
    /// reused for the rest (#214): one slot per entry of `job.tools`. The
    /// geometry is a function of the tool setting's tool and the job's
    /// controlled point only (`tool_geometry`), and the job is this
    /// replay's own and never changes, so the entry's index is the whole
    /// key. A tool whose geometry is refused is not stored.
    geometry: Vec<Option<ToolGeom>>,
    /// The tool of the last replayed move and the controlled point
    /// ([radius, z]) where that move ended: what a `CarriageKeptWithin` tool
    /// change (#421) is measured from.
    last: Option<(String, [f64; 2])>,
}

impl TurnReplay {
    pub fn new(job: TurningJob) -> Result<Self, String> {
        // The same setup validation as planning.
        TurnSession::new(&job, &std::sync::atomic::AtomicBool::new(false))?;
        let tol = job.tolerance_mm;
        Ok(Self {
            part: Some(job.part.envelope(tol / 4.)?),
            bore: bore_envelope(&job)?,
            stock: Some(TurnStock::new(job.stock.clone())?),
            geometry: job.tools.iter().map(|_| None).collect(),
            job,
            last_cut: None,
            last_thread: None,
            last: None,
        })
    }

    /// Continue from `stock` (the stock at the next move's start).
    pub fn with_stock(mut self, stock: TurnStock) -> Result<Self, String> {
        if stock.spec() != &self.job.stock {
            return Err("replay stock differs from the setup's".into());
        }
        self.stock = Some(stock);
        Ok(self)
    }

    /// Check one move (a line or an arc in the XZ plane, in program
    /// coordinates) and return its stock change; the stock advances only
    /// when it passes.
    pub fn motion(&mut self, motion: &Motion) -> Result<TurnDelta, String> {
        let (start, end, arc) = match motion.curve {
            Curve::Line { start, end } => (start, end, None),
            Curve::Arc {
                start,
                end,
                center,
                plane: Plane::Xz,
                sweep_rad,
            } => (start, end, Some((center, sweep_rad))),
            _ => {
                return Err("lathe moves are replayed as lines and arcs in the XZ plane".into());
            }
        };
        if start[1] != 0. || end[1] != 0. || arc.is_some_and(|(c, _)| c[1] != 0.) {
            return Err("lathe moves lie in the XZ plane (y 0)".into());
        }
        let index = self
            .job
            .tools
            .iter()
            .position(|t| t.tool.id == motion.tool)
            .ok_or_else(|| {
                format!(
                    "{}: tool {:?} is not in the setup",
                    motion.operation, motion.tool
                )
            })?;
        let setting = &self.job.tools[index];
        let never = std::sync::atomic::AtomicBool::new(false);
        let mut planner = Planner {
            job: &self.job,
            cancel: &never,
            part: self.part.take().ok_or("replay state lost")?,
            bore: self.bore.take(),
            stock: self.stock.take().ok_or("replay state lost")?,
            events: vec![],
            deltas: vec![],
            position: [0., 0.],
            emitted: [start[0], start[2]],
            standing: false,
            asking: None,
            over: vec![],
            next_id: motion.id,
            guard: self.job.tolerance_mm,
            last_cut: self.last_cut,
            last_thread: self.last_thread,
            spindle: Spin::Rpm(0.),
        };
        // A thread operation's moves are checked against the part with its
        // thread cut, exactly as the planner checked them.
        let operation = self
            .job
            .operations
            .iter()
            .find(|o| o.id() == motion.operation);
        let plain = (planner.part.clone(), planner.bore.clone());
        let slot = &mut self.geometry[index];
        let last = self.last.clone();
        let result = (|| {
            let geom: &ToolGeom = match slot {
                Some(geom) => geom,
                None => slot.insert(planner.geometry(&setting.tool)?),
            };
            if let (Some(bound), Some((previous, old))) = (self.job.tool_change.tip_within(), &last)
                && *previous != motion.tool
            {
                // A tool change with the carriage kept within a stated bound
                // (#421), as the planner checks it: the new tool everywhere
                // it can be from its T word (the box about where the tool
                // before it stopped) to the end of its regroup rapid, which
                // is where this move, its first, starts. Before the move
                // itself, on the stock as the old tool left it.
                let mut report = TurnReport {
                    id: motion.operation.clone(),
                    passes: 0,
                    moves: 0,
                    cut_length_mm: 0.,
                    min_part_clearance_mm: f64::INFINITY,
                    min_holder_clearance_mm: f64::INFINITY,
                    max_model_hull_error_mm: None,
                    left_for_another_setup_z_mm: vec![],
                    left_for_another_tool_z_mm: vec![],
                    thread_uncut_z_mm: vec![],
                    exit_back_off: None,
                };
                planner.position = [start[2] - geom.tip[0], start[0] - geom.tip[1]];
                // Read back, the regroup goes where the posted program writes
                // the start position (at the control's resolution), and the
                // tool before it stopped where its last block put it: the
                // box checked here is about those points, which need not be
                // the plan's (#424). Said so after the check's own words;
                // the posting run names the setup's start and the
                // resolution (`posted.PostedRun`, which knows both).
                planner
                    .regroup(
                        geom,
                        &motion.operation,
                        previous,
                        *old,
                        bound,
                        [start[0], start[2]],
                        &mut report,
                    )
                    .map_err(|error| {
                        format!(
                            "{error} ({REGROUP_READ_BACK}: the tool before it stopped at radius {}, z {} and the regroup rapid goes to radius {}, z {}, as written)",
                            old[0], old[1], start[0], start[2]
                        )
                    })?;
            }
            if let Some(op) = operation {
                let (part, bore) = thread_relief(
                    op,
                    &setting.tool,
                    geom.inner,
                    &planner.part,
                    planner.bore.as_ref(),
                )?;
                planner.part = part;
                planner.bore = bore;
            }
            let t = geom.tip;
            // Program point to nose center: (u, v) = (z, r) less the tip.
            planner.position = [start[2] - t[0], start[0] - t[1]];
            let to = [end[2] - t[0], end[0] - t[1]];
            let feed = (motion.kind != MoveKind::Rapid).then_some(1.);
            let mut report = TurnReport {
                id: motion.operation.clone(),
                passes: 0,
                moves: 0,
                cut_length_mm: 0.,
                min_part_clearance_mm: f64::INFINITY,
                min_holder_clearance_mm: f64::INFINITY,
                max_model_hull_error_mm: setting
                    .tool
                    .body
                    .as_ref()
                    .and_then(|b| b.model.as_ref())
                    .and_then(|m| m.max_hull_error_mm),
                left_for_another_setup_z_mm: vec![],
                left_for_another_tool_z_mm: vec![],
                thread_uncut_z_mm: vec![],
                exit_back_off: None,
            };
            // Program point to nose center: a translation, the arc's center
            // with it.
            let arc = arc.map(|(c, sweep)| ([c[2] - t[0], c[0] - t[1]], sweep));
            planner.travel(
                geom,
                &motion.operation,
                arc,
                to,
                motion.kind,
                feed,
                &mut report,
            )
        })();
        let delta = planner.deltas.pop();
        // The plain part and bore for the next move (the relief belongs to
        // this move's operation only).
        self.part = Some(plain.0);
        self.bore = plain.1;
        self.stock = Some(planner.stock);
        self.last_cut = planner.last_cut;
        self.last_thread = planner.last_thread;
        if result.is_ok() {
            self.last = Some((motion.tool.clone(), [end[0], end[2]]));
        }
        if let Err(error) = result {
            // The planner's hint is about the plan (an insert that does not
            // fit the profile). A move read back from a posted program was
            // planned clear: what differs is the posting, which rounds words
            // to the control's resolution (and bounds arcs and chords to
            // min(machine, setup) tolerance when the setup's tolerance is
            // supplied, or the machine's tolerance_mm otherwise). Say so,
            // and what to change.
            return Err(
                match error.split_once("; check the insert's angles against the profile") {
                    Some((what, rest)) => format!(
                        "{what}, in the program as it was read back: a posted move is rounded to the control's \
                         resolution, and an arc (or the chords it is written as) lies within the smaller of the \
                         machine's tolerance_mm and the setup's tolerance_mm ({}) of the planned one, which is \
                         more than the setup's tolerance allows here. Post with more decimals if the controller \
                         accepts them (with a machine tolerance_mm to match), or raise the setup's \
                         tolerance_mm{rest}",
                        self.job.tolerance_mm
                    ),
                    None => error,
                },
            );
        }
        Ok(delta.unwrap_or(TurnDelta {
            motion_id: motion.id,
            changes: vec![],
            rings: vec![],
        }))
    }
}

/// The turned stock compared with the part (a lathe run's material check).
///
/// Gouges are excluded per move, exactly: every planned (and every replayed
/// posted) move's insert is checked against the part and its bore as it is
/// made, so no stock can be removed inside the part beyond the tolerance;
/// the report records that proof. Leftover material is compared per z bin of
/// the stock (its radius bounds against the part's radius range over the
/// bin, outside and in the bore), and over each declared face groove (the
/// rings removed against the groove; its bottom corners keep the blade's
/// nose radii by definition). Behind the part (toward the chuck) is not
/// compared.
pub fn material_report(job: &TurningJob, stock: &TurnStock) -> Result<serde_json::Value, String> {
    use serde_json::json;
    let tol = job.tolerance_mm;
    let part = job.part.envelope(tol / 4.)?;
    let bore = job
        .bore
        .as_ref()
        .map(|b| b.envelope(tol / 4.))
        .transpose()?;
    let [z_lo, z_hi] = job.part.z_range();
    let pi = std::f64::consts::PI;
    let (mut definite, mut possible) = (0usize, 0usize);
    // Of those, the cells behind a gripping chuck's face: [definite, possible].
    let mut held = [0usize; 2];
    let mut volume = [0f64; 2];
    let mut findings = vec![];
    for (i, c) in stock.cells().iter().enumerate() {
        let [z0, z1] = stock.bin(i);
        if z1 <= z_lo {
            continue;
        }
        let h = z1 - z0;
        let mut check = |side: &str,
                         actual: [f64; 2],
                         target: [f64; 2],
                         definite_excess: bool,
                         possible_excess: bool,
                         excess: [f64; 2]| {
            if !(definite_excess || possible_excess) {
                return;
            }
            if definite_excess {
                definite += 1;
                volume[0] += excess[0];
            } else {
                possible += 1;
            }
            volume[1] += excess[1];
            let mut finding = json!({
                "cell_index": i,
                "z_mm": [z0, z1],
                "side": side,
                "actual_radius_mm": actual,
                "target_radius_mm": target,
                "residual": if definite_excess { "definite_excess" } else { "possible_excess" },
            });
            // With a grip (#418): leftover behind the chuck face is in the
            // length the jaws hold, which this chucking cannot machine.
            if job.grip.is_some() && z0 < job.chuck_z_mm {
                finding["behind_chuck_face"] = json!(true);
                held[usize::from(!definite_excess)] += 1;
            }
            findings.push(finding);
        };
        let actual = [c.outer.lower_mm, c.outer.upper_mm];
        // In front of the face the part has no material.
        let target = if z0 >= z_hi {
            [0., 0.]
        } else {
            part.radius_range(z0.max(z_lo), z1.min(z_hi))
                .unwrap_or([0., 0.])
        };
        let annulus = |outer: f64, inner: f64| pi * (outer.powi(2) - inner.powi(2)).max(0.) * h;
        check(
            "outer",
            actual,
            target,
            c.outer.lower_mm > target[1] + tol && c.outer.lower_mm > c.inner.upper_mm,
            c.outer.upper_mm > target[0] + tol && c.outer.upper_mm > c.inner.lower_mm,
            [
                annulus(c.outer.lower_mm, target[1]),
                annulus(c.outer.upper_mm, target[0]),
            ],
        );
        if let Some(bore) = &bore
            && let Some(hole) = bore.radius_range(z0.max(z_lo), z1.min(z_hi))
            && z0 < z_hi
        {
            let actual = [c.inner.lower_mm, c.inner.upper_mm];
            check(
                "bore",
                actual,
                hole,
                c.inner.upper_mm < hole[0] - tol,
                c.inner.lower_mm < hole[1] - tol,
                [
                    annulus(hole[0], c.inner.upper_mm),
                    annulus(hole[1], c.inner.lower_mm),
                ],
            );
        }
    }
    // Face grooves: the rings certainly removed against each groove.
    let rn = job
        .tools
        .iter()
        .filter(|t| matches!(t.tool.insert, super::tool::Insert::FaceGroove { .. }))
        .map(|t| t.tool.nose_radius_mm)
        .fold(0., f64::max);
    for (k, g) in job.face_grooves.iter().enumerate() {
        let rect = [g.bottom_z_mm, z_hi, g.inner_radius_mm, g.outer_radius_mm];
        let area = (rect[1] - rect[0]) * (rect[3] - rect[2]);
        let covered: f64 = stock
            .rings()
            .iter()
            .map(|r| {
                let dz = r[1].min(rect[1]) - r[0].max(rect[0]);
                let dr = r[3].min(rect[3]) - r[2].max(rect[2]);
                dz.max(0.) * dr.max(0.)
            })
            .sum();
        let left = (area - covered).max(0.);
        // The blade's nose radii stay in the two bottom corners (by the
        // groove's definition); the removed rings are rectangles, which
        // credit neither corner's rn x rn square. And the tolerance along
        // the walls and bottom.
        let allowed = 2. * rn * rn + tol * (2. * (rect[1] - rect[0]) + (rect[3] - rect[2]));
        if left > allowed {
            definite += 1;
            let mean_r = (g.inner_radius_mm + g.outer_radius_mm) / 2.;
            volume[0] += 2. * pi * mean_r * (left - allowed);
            volume[1] += 2. * pi * g.outer_radius_mm * left;
            findings.push(json!({
                "face_groove": k,
                "z_mm": [rect[0], rect[1]],
                "side": "face_groove",
                "uncut_area_mm2": left,
                "allowed_area_mm2": allowed,
                "residual": "definite_excess",
            }));
        }
    }
    let assessment = if definite > 0 {
        "definite_excess"
    } else if possible > 0 {
        "possible_excess"
    } else {
        "within_tolerance"
    };
    let mut report = json!({
        "algorithm": "turn-radius-bounds-v1",
        "comparison_tolerance_mm": tol,
        "complete": true,
        "residual": {
            "assessment": assessment,
            "definite_cells": definite,
            "possible_only_cells": possible,
            "volume_mm3": volume,
        },
        "gouge": {
            "assessment": "within_tolerance",
            "definite_cells": 0,
            "possible_only_cells": 0,
            "volume_mm3": [0., 0.],
            "proof": "every move's insert checked against the part and bore as it was made",
        },
        "findings": findings,
    });
    // With a grip (#418): how much of the leftover lies behind the chuck
    // face, where the jaws hold the work: another chucking's to machine.
    if let Some(grip) = &job.grip {
        report["held"] = json!({
            "z_mm": grip.span(job.chuck_z_mm),
            "definite_cells": held[0],
            "possible_only_cells": held[1],
        });
    }
    Ok(report)
}

/// Plan a turning job: every operation, then home.
pub fn plan(job: &TurningJob, cancel: &dyn CancelSignal) -> Result<TurnPlan, String> {
    let mut session = TurnSession::new(job, cancel)?;
    for (i, op) in job.operations.iter().enumerate() {
        session.operation(op, job.operations.get(i + 1).map(|o| o.tool()))?;
    }
    session.finish()?;
    Ok(TurnPlan {
        tools: session.tools(),
        events: session.planner.events,
        reports: session.reports,
        stock: session.planner.stock,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plan(job: &TurningJob) -> Result<TurnPlan, String> {
        super::plan(job, &std::sync::atomic::AtomicBool::new(false))
    }

    #[test]
    fn recorded_move_changes_replay_to_the_final_stock() {
        for j in [job(), bore_job()] {
            let never = std::sync::atomic::AtomicBool::new(false);
            let mut session = TurnSession::new(&j, &never).unwrap();
            let mut replay = TurnStock::new(j.stock.clone()).unwrap();
            let mut motions = 0;
            for (i, op) in j.operations.iter().enumerate() {
                session
                    .operation(op, j.operations.get(i + 1).map(|o| o.tool()))
                    .unwrap();
                let events = session.take_events();
                let deltas = session.take_deltas();
                let ids: Vec<u64> = events
                    .iter()
                    .filter_map(|e| match e {
                        Event::Motion { motion } => Some(motion.id),
                        _ => None,
                    })
                    .collect();
                assert_eq!(ids, deltas.iter().map(|d| d.motion_id).collect::<Vec<_>>());
                for d in &deltas {
                    replay.apply_move(&d.changes, &d.rings).unwrap();
                }
                motions += ids.len();
                // Every move of an operation is attributed to it.
                assert!(events.iter().all(|e| match e {
                    Event::Motion { motion } => motion.operation == op.id(),
                    _ => true,
                }));
            }
            session.finish().unwrap();
            for d in session.take_deltas() {
                replay.apply_move(&d.changes, &d.rings).unwrap();
            }
            assert!(motions > 0);
            assert_eq!(replay.cells(), session.stock().cells());
            assert_eq!(replay.rings(), session.stock().rings());
            assert_eq!(replay.cells(), plan(&j).unwrap().stock.cells());
        }
    }

    fn lathe_manifest(j: &TurningJob) -> crate::stream::StreamManifest {
        use crate::stream::{RunIdentity, RunStockSpec, StreamManifest};
        let setup = TurnSetup {
            part: j.part.clone(),
            bore: j.bore.clone(),
            chuck_z_mm: j.chuck_z_mm,
            grip: j.grip,
            tools: j.tools.clone(),
            operations: j.operations.clone(),
            clearance_mm: j.clearance_mm,
            tolerance_mm: j.tolerance_mm,
            feed_per_rev: j.feed_per_rev,
            face_grooves: j.face_grooves.clone(),
            controlled_point: j.controlled_point,
            tool_change: j.tool_change,
        };
        let manifest = StreamManifest {
            initial_stock: None,
            version: 1,
            run: RunIdentity {
                id: "lathe".into(),
                revision: "1".into(),
            },
            stock: RunStockSpec::Turn(j.stock.clone()),
            tools: setup.proxy_tools(),
            initial_position_mm: [j.initial_position_mm[0], 0., j.initial_position_mm[1]],
            sweep: crate::stock::SweepOptions::default(),
            operations: vec![],
            verification: None,
            tool_change: None,
            rapid_retracts: false,
            turning: Some(setup),
            end_position: None,
        };
        // The manifest's wire form reads back to the same manifest.
        let bytes = manifest.canonical_bytes().unwrap();
        let read: StreamManifest = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(read.canonical_bytes().unwrap(), bytes);
        manifest
    }

    #[test]
    fn a_lathe_run_streams_every_move_with_its_stock_change() {
        use crate::stream::{
            CHECKPOINT_FRAME_LIMIT, DEFAULT_FRAME_LIMIT, StreamProducer, StreamReceiver,
        };
        let kind = |f: &[u8]| u16::from_le_bytes([f[10], f[11]]);
        for j in [job(), bore_job(), groove_job()] {
            let manifest = lathe_manifest(&j);
            let never = std::sync::atomic::AtomicBool::new(false);
            let mut producer = StreamProducer::new(manifest.clone()).unwrap();
            let mut frames = vec![];
            crate::regeneration::run_turning(&mut producer, &never, |f| {
                frames.push(f.to_vec());
                Ok(())
            })
            .unwrap();
            let batch = plan(&j).unwrap();
            let moves = batch
                .events
                .iter()
                .filter(|e| matches!(e, Event::Motion { .. }))
                .count();
            // An independent receiver replays the frames.
            let mut receiver = StreamReceiver::new(manifest.clone()).unwrap();
            let (mut seen, mut checkpoint) = (0, None);
            let mut operations = vec![];
            for f in &frames {
                match kind(f) {
                    10 => {
                        receiver.accept(f, DEFAULT_FRAME_LIMIT).unwrap();
                        seen += 1;
                        if seen == moves / 2 {
                            checkpoint =
                                Some((seen, receiver.checkpoint(CHECKPOINT_FRAME_LIMIT).unwrap()));
                        }
                    }
                    7 => {
                        let control = crate::stream::decode_operation_control(
                            &manifest,
                            f,
                            DEFAULT_FRAME_LIMIT,
                        )
                        .unwrap();
                        if control["stage"] == "begin" {
                            operations.push(control["operation"].as_str().unwrap().to_string());
                        }
                    }
                    4 => receiver.accept_end(f, DEFAULT_FRAME_LIMIT).unwrap(),
                    other => panic!("unexpected frame kind {other}"),
                }
            }
            assert!(receiver.is_finished());
            assert_eq!(seen, moves);
            assert_eq!(
                operations,
                j.operations
                    .iter()
                    .map(|o| o.id().to_string())
                    .collect::<Vec<_>>()
            );
            let streamed = receiver.run_stock().turn().unwrap();
            assert_eq!(streamed.cells(), batch.stock.cells());
            assert_eq!(streamed.rings(), batch.stock.rings());
            // A checkpoint restores mid-run and replays the rest identically.
            let (at, bytes) = checkpoint.unwrap();
            let mut restored =
                StreamReceiver::from_checkpoint(manifest.clone(), &bytes, CHECKPOINT_FRAME_LIMIT)
                    .unwrap();
            assert_eq!(restored.completed(), at as u64);
            for f in frames.iter().filter(|f| kind(f) == 10).skip(at) {
                restored.accept(f, DEFAULT_FRAME_LIMIT).unwrap();
            }
            assert_eq!(
                restored.run_stock().turn().unwrap().cells(),
                batch.stock.cells()
            );
            // A frame applied twice is refused.
            let first = frames.iter().find(|f| kind(f) == 10).unwrap();
            assert!(restored.accept(first, DEFAULT_FRAME_LIMIT).is_err());
            // Cancelled mid-run: an error, and nothing after it.
            let polls = std::cell::Cell::new(0);
            let cancel = || {
                polls.set(polls.get() + 1);
                polls.get() > 40
            };
            let mut producer = StreamProducer::new(manifest).unwrap();
            let mut sent = 0;
            assert!(
                crate::regeneration::run_turning(&mut producer, &cancel, |_| {
                    sent += 1;
                    Ok(())
                })
                .is_err()
            );
            assert!(sent < frames.len());
        }
    }

    /// Replays every planned move (as a posted program read back would be)
    /// and checks the replay accepts it and ends with the planned stock;
    /// then replays the plan again up to its first thread pass and offers
    /// that pass `deeper` mm deeper toward the part, which must be refused.
    fn replay_threads(j: &TurningJob, batch: &TurnPlan, deeper: f64) {
        let mut replay = TurnReplay::new(j.clone()).unwrap();
        let mut stock = TurnStock::new(j.stock.clone()).unwrap();
        for e in &batch.events {
            if let Event::Motion { motion } = e {
                let d = replay.motion(motion).unwrap();
                stock.apply_move(&d.changes, &d.rings).unwrap();
            }
        }
        assert_eq!(stock.cells(), batch.stock.cells());
        let mut replay = TurnReplay::new(j.clone()).unwrap();
        for e in &batch.events {
            if let Event::Motion { motion } = e {
                if motion.kind == MoveKind::Thread {
                    let mut deep = motion.clone();
                    if let Curve::Line { start, end } = &mut deep.curve {
                        start[0] -= deeper;
                        end[0] -= deeper;
                    }
                    let error = replay.motion(&deep).unwrap_err();
                    assert!(error.contains("into the part"), "{error}");
                    // A read-back move's refusal names the posting and the
                    // two tolerances, not the insert's angles.
                    assert!(
                        error.contains("in the program as it was read back")
                            && error.contains("machine's tolerance_mm")
                            && !error.contains("insert's angles"),
                        "{error}"
                    );
                    return;
                }
                replay.motion(motion).unwrap();
            }
        }
        panic!("no thread pass");
    }

    #[test]
    fn replayed_moves_remove_the_planned_stock() {
        for j in [job(), bore_job(), groove_job()] {
            let batch = plan(&j).unwrap();
            let mut replay = TurnReplay::new(j.clone()).unwrap();
            let mut stock = TurnStock::new(j.stock.clone()).unwrap();
            for e in &batch.events {
                if let Event::Motion { motion } = e {
                    let d = replay.motion(motion).unwrap();
                    stock.apply_move(&d.changes, &d.rings).unwrap();
                }
            }
            assert_eq!(stock.cells(), batch.stock.cells());
            assert_eq!(stock.rings(), batch.stock.rings());
        }
        // A move into the part is refused, and the stock is unchanged.
        let j = job();
        let mut replay = TurnReplay::new(j.clone()).unwrap();
        let tool = j.tools[0].tool.id.clone();
        let into = Motion {
            id: 1,
            operation: "finish".into(),
            tool,
            curve: Curve::Line {
                start: [12., 0., 1.],
                end: [5., 0., -15.],
            },
            kind: MoveKind::Cut,
            feed_mm_min: Some(100.),
        };
        assert!(replay.motion(&into).unwrap_err().contains("into the part"));
        assert_eq!(
            replay.stock.as_ref().unwrap().cells(),
            TurnStock::new(j.stock.clone()).unwrap().cells()
        );
    }

    #[test]
    fn material_report_finds_leftover_material_and_proves_no_gouge() {
        let j = job();
        let finished = plan(&j).unwrap();
        let report = material_report(&j, &finished.stock).unwrap();
        assert_eq!(report["gouge"]["definite_cells"], 0);
        assert_eq!(report["complete"], true);
        // Only the sharp inside corner at the shoulder (z -20) keeps material
        // the 0.8 mm nose cannot reach.
        for f in report["findings"].as_array().unwrap() {
            if f["residual"] == "definite_excess" {
                let z = f["z_mm"].as_array().unwrap();
                assert!(
                    z[0].as_f64().unwrap() >= -20. && z[1].as_f64().unwrap() <= -18.9,
                    "{f}"
                );
            }
        }
        // The bare stock: everything beyond the part is leftover material.
        let bare = TurnStock::new(j.stock.clone()).unwrap();
        let report = material_report(&j, &bare).unwrap();
        assert_eq!(report["residual"]["assessment"], "definite_excess");
        let all = report["residual"]["definite_cells"].as_u64().unwrap();
        let rough = j.operations[..2].to_vec();
        let mut roughed = j.clone();
        roughed.operations = rough;
        let report = material_report(&j, &plan(&roughed).unwrap().stock).unwrap();
        let left = report["residual"]["definite_cells"].as_u64().unwrap();
        assert!(0 < left && left < all, "{left} {all}");
    }

    #[test]
    fn cancellation_returns_no_plan() {
        let j = job();
        assert_eq!(super::plan(&j, &|| true).err().as_deref(), Some(CANCELLED));
        // Cancelled mid-plan, after some moves: still no result.
        let polls = std::cell::Cell::new(0);
        let after = || {
            polls.set(polls.get() + 1);
            polls.get() > 20
        };
        assert_eq!(super::plan(&j, &after).err().as_deref(), Some(CANCELLED));
        assert!(polls.get() > 20);
        assert!(plan(&j).is_ok());
    }
    use crate::{
        motion::{Program, ProgramValidator, WorkFrame},
        turning::tool::{Holder, Insert},
    };

    /// A tool with camlib's rectangular holder (`Holder::rectangle`).
    #[allow(clippy::too_many_arguments)]
    fn test_tool(
        id: String,
        insert: Insert,
        nose_radius_mm: f64,
        side: TurnSide,
        hand: Hand,
        width: f64,
        length: f64,
        offset: f64,
    ) -> TurningTool {
        let holder =
            Holder::rectangle(&insert, nose_radius_mm, side, width, length, offset).unwrap();
        let body = Some(test_body(&insert, side));
        TurningTool {
            id,
            insert,
            nose_radius_mm,
            side,
            hand,
            holder,
            body,
        }
    }
    /// The test tools' body, physically plausible for the tests' parts:
    /// outside, a 3 mm positive insert (7 degrees clearance) on a flat seat,
    /// the holder 10 mm below the face to 2 mm above; inside a bore, a
    /// 1.5 mm insert (11 degrees), the bar 1.5 mm below to 1 mm above; a face
    /// grooving blade curved for the tests' 8..14 mm grooves.
    fn test_body(insert: &Insert, side: TurnSide) -> crate::turning::body::ToolBody {
        use crate::turning::body::{InsertBody, ToolBody};
        let edge = match insert {
            Insert::Outline { .. } => 5.,
            Insert::Groove { .. } | Insert::Thread { .. } => 90.,
            Insert::FaceGroove { .. } => 0.,
            Insert::Drill { .. } => 0.,
        };
        let inner = side == TurnSide::Inner;
        ToolBody {
            insert: (!matches!(insert, Insert::Drill { .. })).then_some(InsertBody {
                insert_thickness_mm: if inner { 1.5 } else { 3. },
                insert_clearance_deg: if inner { 11. } else { 7. },
                rake_deg: 0.,
                inclination_deg: 0.,
                edge_deg: edge,
                curved_for_diameter_mm: matches!(insert, Insert::FaceGroove { .. })
                    .then_some([8., 14.]),
                blade_clearance: None,
                size_tolerance: None,
            }),
            holder_y_mm: if inner { [-1.5, 1.] } else { [-10., 2.] },
            bar_axis_y_mm: 0.,
            solid_bar: None,
            model: None,
        }
    }
    fn rebuild_holder(tool: &mut TurningTool, width: f64, length: f64, offset: f64) {
        tool.holder = Holder::rectangle(
            &tool.insert,
            tool.nose_radius_mm,
            tool.side,
            width,
            length,
            offset,
        )
        .unwrap();
    }

    fn job() -> TurningJob {
        let tool = test_tool(
            "cnmg".into(),
            Insert::iso_turning(80., 95., 12., 0.8).unwrap(),
            0.8,
            TurnSide::Outer,
            Hand::Right,
            20.,
            100.,
            0.,
        );
        TurningJob {
            id: "shaft".into(),
            stock: TurnStockSpec {
                version: 1,
                units: "mm".into(),
                z_min_mm: -60.,
                z_max_mm: 2.,
                outer_radius_mm: 20.,
                bore_radius_mm: 0.,
                cell_mm: 0.25,
                max_cells: 10_000,
                sections: vec![],
            },
            part: TurnProfile {
                points: vec![
                    [0., 0., 0.],
                    [10., 0., 0.],
                    [10., -20., 0.],
                    [15., -20., 0.],
                    [15., -40., 0.],
                ],
            },
            bore: None,
            chuck_z_mm: -50.,
            grip: None,
            tools: vec![TurnToolSetting {
                tool,
                number: 1,
                offset: 1,
                carriage_to_tip_mm: None,
            }],
            operations: vec![
                TurnOperation::Face {
                    id: "face".into(),
                    tool: "cnmg".into(),
                    z_mm: 0.,
                    stepdown_mm: 1.,
                    feed_mm_rev: 0.15,
                    rpm: 1200.,
                    surface_speed_m_min: None,
                },
                TurnOperation::Rough {
                    id: "rough".into(),
                    tool: "cnmg".into(),
                    depth_of_cut_mm: 2.,
                    allowance_mm: 0.3,
                    feed_mm_rev: 0.25,
                    rpm: 1200.,
                    surface_speed_m_min: None,
                    retract_mm: 0.5,
                    z_from_mm: None,
                    z_to_mm: None,
                },
                TurnOperation::Finish {
                    id: "finish".into(),
                    tool: "cnmg".into(),
                    allowance_mm: 0.,
                    feed_mm_rev: 0.1,
                    rpm: 1500.,
                    surface_speed_m_min: None,
                    compensation: Default::default(),
                    z_from_mm: None,
                    z_to_mm: None,
                },
            ],
            initial_position_mm: [30., 20.],
            clearance_mm: 2.,
            tolerance_mm: 1e-3,
            feed_per_rev: false,
            controlled_point: ControlledPoint::Tip,
            tool_change: TurnToolChange::TipKept,
            face_grooves: vec![],
        }
    }

    #[test]
    fn face_rough_and_finish_a_shaft() {
        let j = job();
        let plan = plan(&j).unwrap();
        assert_eq!(plan.reports.len(), 3);
        assert_eq!(plan.reports[0].passes, 2); // 2 mm of face stock, 1 mm steps
        assert!(plan.reports[1].passes >= 5);
        // The finish leaves the part's size: diameters at r 10 and r 15
        // where the nose ran along them, never below.
        for (i, c) in plan.stock.cells().iter().enumerate() {
            let [z0, z1] = plan.stock.bin(i);
            if z0 >= -18.5 && z1 <= -1.5 {
                assert!(
                    (c.outer.upper_mm - 10.).abs() < 1e-6 && c.outer.lower_mm >= 10. - 1e-6,
                    "{z0} {c:?}"
                );
            }
            if z0 >= -38.5 && z1 <= -21.5 {
                assert!(
                    (c.outer.upper_mm - 15.).abs() < 1e-6 && c.outer.lower_mm >= 15. - 1e-6,
                    "{z0} {c:?}"
                );
            }
            if z0 >= 0. {
                assert_eq!(c.outer.upper_mm, 0., "faced {z0}");
            }
        }
        assert!(
            plan.reports
                .iter()
                .all(|r| r.min_part_clearance_mm >= -1e-3)
        );
        // A valid program for posting: the XZ plane, spindle before cuts.
        let program = Program {
            version: 1,
            id: "shaft".into(),
            revision: "1".into(),
            units: "mm".into(),
            tolerance_mm: 1e-5,
            frame: WorkFrame::identity(),
            initial_position_mm: [30., 0., 20.],
            tools: plan.tools.clone(),
            events: plan.events.clone(),
        };
        ProgramValidator::new(&program, None)
            .unwrap()
            .consume(&program.events)
            .unwrap();
    }

    #[test]
    fn roughing_leaves_the_allowance_on_every_diameter() {
        let mut j = job();
        j.operations.truncate(2); // face, rough
        let plan = plan(&j).unwrap();
        for (i, c) in plan.stock.cells().iter().enumerate() {
            let [z0, z1] = plan.stock.bin(i);
            for (lo, hi, r) in [(-18.5, -1.5, 10.), (-38.5, -21.5, 15.)] {
                if z0 >= lo && z1 <= hi {
                    assert!(
                        c.outer.upper_mm <= r + 0.3 + 1e-6 && c.outer.lower_mm >= r + 0.3 - 1e-6,
                        "{z0} {c:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn a_pass_at_a_diameters_level_ends_where_the_path_leaves_it() {
        // #426. A diameter at r 11.1, then a taper that starts on that
        // level and rises to r 16 ten millimetres on, then the next
        // diameter. The pass at 11.1 ends at the start of the taper.
        let taper = [[0., 11.1], [-19.74, 11.1], [-29.5, 16.], [-40., 16.]];
        assert_eq!(first_reach(&taper, 11.1, false), Some(-19.74));
        // The taper's start a rounding above or below the level.
        for off in [5e-10, -5e-10, 1e-15, -1e-15] {
            let mut chain = taper;
            chain[1][1] += off;
            let reach = first_reach(&chain, 11.1, false).unwrap();
            assert!((reach + 19.74).abs() < 1e-8, "{off}: {reach}");
        }
        // A pass above the diameter crosses the taper where it always did,
        // one above everything meets nothing, and a square shoulder (both
        // ends at one z) is where the diameter's own pass ends.
        let near = |reach: Option<f64>, u: f64| {
            assert!(reach.is_some_and(|r| (r - u).abs() < 1e-9), "{reach:?} {u}")
        };
        near(first_reach(&taper, 13.55, false), -24.62);
        assert_eq!(first_reach(&taper, 16., false), None);
        let shoulder = [[0., 11.1], [-18.9, 11.1], [-18.9, 16.], [-40., 16.]];
        assert_eq!(first_reach(&shoulder, 11.1, false), Some(-18.9));
        // A diameter whose two ends round either side of the level is on it
        // over its whole length: the pass runs to the shoulder, not to where
        // the rounding crosses the level halfway along.
        let rounded = [[0., 11.1 - 1e-12], [-18.9, 11.1 + 1e-12], [-18.9, 16.]];
        assert_eq!(first_reach(&rounded, 11.1, false), Some(-18.9));
        // A taper that rises to the diameter in front of it is not beyond
        // the diameter's level: the pass runs past it and along the
        // diameter; a pass below the level stops on that taper.
        let before = [[0., 9.], [-5., 11.1], [-20., 11.1], [-30., 16.]];
        assert_eq!(first_reach(&before, 11.1, false), Some(-20.));
        near(first_reach(&before, 10.05, false), -2.5);

        // An arc tangent to the diameter (a fillet of radius 1.9 about
        // (z -20, r 9), from the diameter at r 7.1 up to a shoulder), as
        // `chain` approximates it: the first chord lies along the diameter
        // (the tangent at the arc's start) and the second leaves it.
        use std::f64::consts::FRAC_PI_2;
        let path = [
            Seg::Line {
                a: [0., 7.1],
                b: [-20., 7.1],
            },
            Seg::Arc {
                a: [-20., 7.1],
                b: [-21.9, 9.],
                c: [-20., 9.],
                sweep: -FRAC_PI_2,
            },
            Seg::Line {
                a: [-21.9, 9.],
                b: [-21.9, 14.],
            },
        ];
        let points = chain(&path, 2.5e-4);
        let (corner, next) = (points[2], points[3]);
        assert!(
            (corner[1] - 7.1).abs() < 1e-12 && corner[0] < -20.,
            "{corner:?}"
        );
        assert!(
            next[1] > 7.1 + 1e-6 && next[0] < corner[0] - 1e-3,
            "{next:?}"
        );
        // The pass at the diameter's level (as stated, and as the chain's
        // own corner has it) ends at that corner, not a chord further on.
        for level in [7.1, corner[1]] {
            let reach = first_reach(&points, level, false).unwrap();
            assert!((reach - corner[0]).abs() < 1e-6, "{level}: {reach}");
        }

        // In a bore the part is outside the pass: a bore diameter at
        // r 10.4, then a taper narrowing to r 7.6.
        let bore = [[0., 10.4], [-10.27, 10.4], [-15.73, 7.6], [-25., 7.6]];
        assert_eq!(first_reach(&bore, 10.4, true), Some(-10.27));
        near(first_reach(&bore, 9., true), -13.);
        assert_eq!(first_reach(&bore, 7.6, true), None);
        let step = [[0., 10.4], [-14.6, 10.4], [-14.6, 7.6], [-25., 7.6]];
        assert_eq!(first_reach(&step, 10.4, true), Some(-14.6));
    }

    fn groove_job() -> TurningJob {
        let mut j = job();
        j.part.points = vec![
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
        j.tools.push(TurnToolSetting {
            // Deeper than the bar's radius, so it can part off.
            tool: test_tool(
                "groove3".into(),
                Insert::Groove {
                    width_mm: 2.,
                    depth_mm: 22.,
                },
                0.2,
                TurnSide::Outer,
                Hand::Right,
                2.,
                60.,
                0.,
            ),
            number: 2,
            offset: 2,
            carriage_to_tip_mm: None,
        });
        j.operations.truncate(2); // face, rough
        j.operations.push(TurnOperation::Groove {
            id: "groove".into(),
            tool: "groove3".into(),
            z_from_mm: -25.,
            z_to_mm: -28.,
            bottom_radius_mm: 12.,
            peck_mm: Some(1.),
            overlap_mm: 0.2,
            feed_mm_rev: 0.05,
            rpm: 800.,
            surface_speed_m_min: None,
        });
        j.operations.push(TurnOperation::PartOff {
            id: "part_off".into(),
            tool: "groove3".into(),
            z_mm: -40.,
            peck_mm: None,
            feed_mm_rev: 0.05,
            rpm: 800.,
            surface_speed_m_min: None,
        });
        j
    }

    #[test]
    fn groove_and_part_off() {
        let j = groove_job();
        let plan = plan(&j).unwrap();
        assert_eq!(plan.reports[2].passes, 2); // a 3 mm groove, a 2 mm blade
        for (i, c) in plan.stock.cells().iter().enumerate() {
            let [z0, z1] = plan.stock.bin(i);
            if z0 >= -27.75 && z1 <= -25.25 {
                assert!((c.outer.upper_mm - 12.).abs() < 1e-6, "groove {z0} {c:?}");
            }
            if z0 >= -41.75 && z1 <= -40.25 {
                assert_eq!(c.outer.upper_mm, 0., "parted {z0}");
            }
        }
        // A groove the profile does not have would cut the part.
        let mut bad = j.clone();
        bad.operations[2] = TurnOperation::Groove {
            id: "groove".into(),
            tool: "groove3".into(),
            z_from_mm: -32.,
            z_to_mm: -35.,
            bottom_radius_mm: 12.,
            peck_mm: None,
            overlap_mm: 0.2,
            feed_mm_rev: 0.05,
            rpm: 800.,
            surface_speed_m_min: None,
        };
        assert!(plan_err(&bad).contains("into the part"));
    }

    /// An operation's moves of a kind: the tool tip's (x, z) at each one's
    /// start and end.
    fn tips(plan: &TurnPlan, op: &str, kind: MoveKind) -> Vec<[[f64; 2]; 2]> {
        plan.events
            .iter()
            .filter_map(|e| match e {
                Event::Motion { motion } if motion.operation == op && motion.kind == kind => {
                    let (a, b) = (motion.curve.start(), motion.curve.end());
                    Some([[a[0], a[2]], [b[0], b[2]]])
                }
                _ => None,
            })
            .collect()
    }

    /// #468: a groove and a part-off after the rough feed from one
    /// clearance over the diameter the rough left (15.3), not from over
    /// the 40 mm bar, and the groove's pecks count from that diameter.
    #[test]
    fn plunges_start_at_the_stock_in_hand() {
        let j = groove_job();
        let plan = plan(&j).unwrap();
        let clearance = j.clearance_mm;
        for op in ["groove", "part_off"] {
            let plunges = tips(&plan, op, MoveKind::Plunge);
            let from = plunges[0][0][0];
            assert!(
                from > 15.3 && from <= 15.3 + clearance + 1e-6,
                "{op}: {plunges:?}"
            );
            // The rapid down to there comes from over the bar.
            let rapids = tips(&plan, op, MoveKind::Rapid);
            assert!(
                rapids
                    .iter()
                    .any(|r| r[0][0] > 20. && (r[1][0] - from).abs() < 1e-9 && r[0][1] == r[1][1]),
                "{op}: {rapids:?}"
            );
        }
        // The first peck (1 mm) ends 1 mm into the stock in hand; before,
        // five pecks were fed between the bar's clearance and it.
        let pecks = tips(&plan, "groove", MoveKind::Plunge);
        assert!((pecks[0][1][0] - 14.3).abs() < 1e-6, "{pecks:?}");
        assert!(pecks.iter().all(|p| p[1][0] < 15.3), "{pecks:?}");
        // The groove and the cut-off are what they were.
        for (i, c) in plan.stock.cells().iter().enumerate() {
            let [z0, z1] = plan.stock.bin(i);
            if z0 >= -27.75 && z1 <= -25.25 {
                assert!((c.outer.upper_mm - 12.).abs() < 1e-6, "groove {z0} {c:?}");
            }
        }
        // With no rough before them, the bar is the stock in hand: the
        // plunges start over it as they always did.
        let mut bare = j.clone();
        bare.operations.remove(1);
        let plan = self::plan(&bare).unwrap();
        let plunges = tips(&plan, "groove", MoveKind::Plunge);
        assert!(plunges[0][0][0] > 20., "{plunges:?}");
    }

    /// #468: a rough over what an earlier rough turned makes no pass.
    #[test]
    fn a_second_rough_over_the_same_stretch_cuts_nothing() {
        let mut j = job();
        j.operations.truncate(2);
        let mut again = j.operations[1].clone();
        if let TurnOperation::Rough { id, .. } = &mut again {
            *id = "rough_again".into();
        }
        j.operations.push(again);
        let plan = plan(&j).unwrap();
        assert!(plan.reports[1].passes > 0);
        assert_eq!(plan.reports[2].passes, 0, "{:?}", plan.reports[2]);
        assert!(tips(&plan, "rough_again", MoveKind::Cut).is_empty());
        // A rough with a smaller depth of cut after it starts from the
        // stock in hand: no pass above what the first one left.
        let mut finer = j.clone();
        if let TurnOperation::Rough {
            depth_of_cut_mm,
            allowance_mm,
            ..
        } = &mut finer.operations[2]
        {
            *depth_of_cut_mm = 0.1;
            *allowance_mm = 0.1;
        }
        let plan = self::plan(&finer).unwrap();
        let cuts = tips(&plan, "rough_again", MoveKind::Cut);
        assert!(!cuts.is_empty());
        assert!(cuts.iter().all(|c| c[0][0] < 15.3), "{cuts:?}");
    }

    /// #461: a cone barrel (r 11 at z 0 to r 13.5 at z -50) with a round
    /// groove of radius 1 centred at r 13, z -35 (its walls the arc, where
    /// it meets the cone), faced and roughed with the shaft's insert, then
    /// grooved with a full-radius blade 2 mm wide (nose radius 1) in one
    /// plunge across z -34..-36 to r 12; `depth` the blade's.
    fn full_radius_job(depth: f64) -> TurningJob {
        let mut j = job();
        // Where the cone (11 + 2.5 t, -50 t) meets the groove's circle.
        let (c, rg): ([f64; 2], f64) = ([13., -35.], 1.);
        let (p, d): ([f64; 2], [f64; 2]) = ([11., 0.], [2.5, -50.]);
        let f = [p[0] - c[0], p[1] - c[1]];
        let (a, b, cc) = (
            d[0] * d[0] + d[1] * d[1],
            2. * (f[0] * d[0] + f[1] * d[1]),
            f[0] * f[0] + f[1] * f[1] - rg * rg,
        );
        let root = (b * b - 4. * a * cc).sqrt();
        let at = |t: f64| [p[0] + d[0] * t, p[1] + d[1] * t];
        let (front, back) = (at((-b - root) / (2. * a)), at((-b + root) / (2. * a)));
        // The arc bulges toward the axis (clockwise going -z); the cone runs
        // below the centre, so the arc is the chord's minor one.
        let half = (front[0] - back[0]).hypot(front[1] - back[1]) / 2.;
        let bulge = -(2. * (half / rg).asin() / 4.).tan();
        j.part.points = vec![
            [0., 0., 0.],
            [11., 0., 0.],
            [front[0], front[1], bulge],
            [back[0], back[1], 0.],
            [13.5, -50., 0.],
        ];
        // Roughed with a 0.4 mm nose: its path (nose and allowance, 0.7 mm off
        // the profile) passes over the groove's 1 mm arc.
        j.tools[0].tool = test_tool(
            "cnmg".into(),
            Insert::iso_turning(80., 95., 12., 0.4).unwrap(),
            0.4,
            TurnSide::Outer,
            Hand::Right,
            20.,
            100.,
            0.,
        );
        j.chuck_z_mm = -55.;
        j.stock.z_min_mm = -70.;
        j.stock.outer_radius_mm = 15.;
        j.tools.push(TurnToolSetting {
            tool: test_tool(
                "full_r".into(),
                Insert::Groove {
                    width_mm: 2.,
                    depth_mm: depth,
                },
                1.,
                TurnSide::Outer,
                Hand::Right,
                2.,
                60.,
                0.,
            ),
            number: 2,
            offset: 2,
            carriage_to_tip_mm: None,
        });
        j.operations.truncate(2); // face, rough
        j.operations.push(TurnOperation::Groove {
            id: "groove".into(),
            tool: "full_r".into(),
            z_from_mm: -34.,
            z_to_mm: -36.,
            bottom_radius_mm: 12.,
            peck_mm: None,
            overlap_mm: 0.2,
            feed_mm_rev: 0.04,
            rpm: 800.,
            surface_speed_m_min: None,
        });
        j
    }

    #[test]
    fn a_full_radius_blade_plunges_a_round_groove_once() {
        let j = full_radius_job(5.);
        // The groove's arc: the cone meets it at z -34.045 and -35.980 (a
        // groove 1.934 mm wide, narrower than the blade).
        let [front, back] = [j.part.points[2], j.part.points[3]];
        assert!((front[1] + 34.045_35).abs() < 1e-4 && (back[1] + 35.979_59).abs() < 1e-4);
        let plan = plan(&j).unwrap();
        assert_eq!(plan.reports[2].passes, 1);
        // One plunge: the nose's centre straight down to r 13 at z -35 (the
        // controlled point is the leading imaginary tip, a nose radius off).
        let cuts: Vec<[f64; 3]> = plan
            .events
            .iter()
            .filter_map(|e| match e {
                Event::Motion { motion }
                    if motion.operation == "groove" && motion.kind != MoveKind::Rapid =>
                {
                    match motion.curve {
                        Curve::Line { end, .. } => Some(end),
                        _ => None,
                    }
                }
                _ => None,
            })
            .collect();
        let deepest = cuts.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
        assert!((deepest - 12.).abs() < 1e-9, "{cuts:?}");
        assert!(cuts.iter().all(|p| (p[2] + 36.).abs() < 1e-9), "{cuts:?}");
        // The stock in the groove is the arc's: in each bin the radius lies
        // between the circle's lowest and highest there.
        let below = |z: f64| 13. - (1. - (z + 35f64).powi(2)).max(0.).sqrt();
        let mut checked = 0;
        for (i, cell) in plan.stock.cells().iter().enumerate() {
            let [z0, z1] = plan.stock.bin(i);
            if z0 >= -35.75 && z1 <= -34.25 {
                // (The bins end at z -35, the arc's lowest point.)
                let (lo, hi) = (below(z0).min(below(z1)), below(z0).max(below(z1)));
                assert!(
                    cell.outer.upper_mm <= hi + 1e-6 && cell.outer.lower_mm >= lo - 1e-6,
                    "bin {z0}..{z1}: {:?}, arc {lo}..{hi}",
                    cell.outer
                );
                checked += 1;
            }
        }
        assert_eq!(checked, 6);
        // Nothing of the part cut, and the plan replays move for move.
        let report = material_report(&j, &plan.stock).unwrap();
        assert_eq!(report["gouge"]["definite_cells"], 0, "{report}");
        let mut replay = TurnReplay::new(j.clone()).unwrap();
        let mut stock = TurnStock::new(j.stock.clone()).unwrap();
        for e in &plan.events {
            if let Event::Motion { motion } = e {
                let d = replay.motion(motion).unwrap();
                stock.apply_move(&d.changes, &d.rings).unwrap();
            }
        }
        assert_eq!(stock.cells(), plan.stock.cells());
        // A full-radius blade 0.1 mm off the arc's centre cuts the part.
        let mut off = j.clone();
        if let TurnOperation::Groove {
            z_from_mm, z_to_mm, ..
        } = &mut off.operations[2]
        {
            (*z_from_mm, *z_to_mm) = (-33.9, -35.9);
        }
        assert!(
            plan_err(&off).contains("into the part"),
            "{}",
            plan_err(&off)
        );
        // Its nose follows no arc: a blade's moves are lines.
        let geom = tool_geometry(&j.tools[1].tool, ControlledPoint::Tip).unwrap();
        assert!(geom.groove && geom.blade == 0.);
    }

    #[test]
    fn a_full_radius_blade_parts_off() {
        // Deeper than the stock's radius, so it reaches the axis; parting off
        // after the roughing (the groove left to the test above).
        let mut j = full_radius_job(22.);
        j.operations.truncate(2);
        j.operations.push(TurnOperation::PartOff {
            id: "part_off".into(),
            tool: "full_r".into(),
            z_mm: -50.,
            peck_mm: None,
            feed_mm_rev: 0.04,
            rpm: 800.,
            surface_speed_m_min: None,
        });
        let plan = plan(&j).unwrap();
        assert_eq!(plan.reports[2].passes, 1);
        for (i, c) in plan.stock.cells().iter().enumerate() {
            let [z0, z1] = plan.stock.bin(i);
            if z0 >= -52. && z1 <= -50. {
                assert_eq!(c.outer.upper_mm, 0., "parted {z0}");
            }
        }
        let report = material_report(&j, &plan.stock).unwrap();
        assert_eq!(report["gouge"]["definite_cells"], 0, "{report}");
    }

    /// A lathe plan posted through the Rust post (`gcode::post_program`,
    /// which decodes every block and compares it with its event) on the
    /// regroup fixture's lathe (X in diameter), with the plan's own tools and
    /// tip-kept tool changes: the program's lines.
    fn posted_blocks(plan: &TurnPlan, j: &TurningJob) -> Vec<String> {
        let fixture: serde_json::Value =
            serde_json::from_str(include_str!("../../fixtures/posts/rust/lathe-regroup.json"))
                .unwrap();
        let mut machine = fixture["machine"].clone();
        machine["tool_change_position_mode"] = "preserve_tip".into();
        machine
            .as_object_mut()
            .unwrap()
            .remove("tool_change_tip_within_mm");
        // Spindle-synchronized threading, as LinuxCNC writes it (G33 K).
        machine["dialect"]["commands"]
            .as_array_mut()
            .unwrap()
            .push(serde_json::json!({"effect": "thread_synchronized", "code": "G33"}));
        machine["tools"] = j
            .tools
            .iter()
            .zip(&plan.tools)
            .map(|(t, proxy)| {
                serde_json::json!({
                    "tool": t.tool.id, "number": t.number, "length_register": t.offset,
                    "gauge_length_mm": proxy.gauge_length_mm, "position_after_mm": null,
                    "diameter_register": null,
                })
            })
            .collect();
        let mut program = fixture["program"].clone();
        let [r, z] = j.initial_position_mm;
        program["initial_position_mm"] = serde_json::json!([r, 0., z]);
        program["tools"] = serde_json::to_value(&plan.tools).unwrap();
        program["events"] = serde_json::to_value(&plan.events).unwrap();
        let input = serde_json::json!({"program": program, "machine": machine}).to_string();
        let report = crate::gcode::post_program(&input, &std::sync::atomic::AtomicBool::new(false))
            .unwrap_or_else(|e| panic!("posting: {e}"));
        let report: serde_json::Value = serde_json::from_str(&report).unwrap();
        report["program"]
            .as_str()
            .unwrap()
            .lines()
            .map(String::from)
            .collect()
    }

    /// The (radius, z) each motion block of a posted lathe program ends at,
    /// read from its words alone (X a diameter, modal X and Z), with its G
    /// word (modal).
    fn read_blocks(lines: &[String]) -> Vec<(u32, [f64; 2])> {
        let (mut g, mut at) = (0, [f64::NAN, f64::NAN]);
        let mut out = vec![];
        for line in lines {
            let mut moved = false;
            // Words only: comments (in parentheses) dropped.
            let mut nested = 0;
            let words: String = line
                .chars()
                .filter(|c| match c {
                    '(' => {
                        nested += 1;
                        false
                    }
                    ')' => {
                        nested -= 1;
                        false
                    }
                    _ => nested == 0,
                })
                .collect();
            for word in words.split_whitespace() {
                let (letter, value) = word.split_at(1);
                match letter {
                    "G" => {
                        if let Ok(v) = value.parse::<u32>()
                            && matches!(v, 0..=3 | 32 | 33)
                        {
                            g = v;
                        }
                    }
                    "X" => {
                        at[0] = value.parse::<f64>().unwrap() / 2.;
                        moved = true;
                    }
                    "Z" => {
                        at[1] = value.parse::<f64>().unwrap();
                        moved = true;
                    }
                    _ => {}
                }
            }
            if moved {
                out.push((g, at));
            }
        }
        out
    }

    /// The shaft of `job` with an M30 x 2 thread (60 degree insert) cut
    /// from its shoulder, infeeding at `infeed_angle_deg`.
    fn thread_job(infeed_angle_deg: f64) -> TurningJob {
        let mut j = job();
        j.tools.push(TurnToolSetting {
            tool: test_tool(
                "thread60".into(),
                Insert::Thread {
                    profile_angle_deg: 60.,
                    depth_mm: 3.,
                },
                0.1,
                TurnSide::Outer,
                Hand::Right,
                16.,
                60.,
                0.,
            ),
            number: 3,
            offset: 3,
            carriage_to_tip_mm: None,
        });
        j.operations.push(TurnOperation::Thread {
            id: "thread".into(),
            tool: "thread60".into(),
            z_start_mm: -20.,
            z_end_mm: -38.,
            major_radius_mm: 15.,
            pitch_mm: 2.,
            depth_mm: 1.227,
            passes: 6,
            infeed_angle_deg,
            spring_passes: 1,
            rpm: 600.,
            surface_speed_m_min: None,
        });
        j
    }

    #[test]
    fn a_thread_infeed_is_held_within_the_flank() {
        // #490: radial (0), modified flank (camlib's default 29.5) and along
        // the flank (30, half the 60 degree profile) are released, and read
        // back from the posted program every pass lies within the finished
        // thread form: behind or ahead of the last pass along z by no more
        // than the depth still to cut times the flank's tangent (the
        // words' last decimal allowed).
        for infeed in [0., 29.5, 30.] {
            let j = thread_job(infeed);
            let plan = plan(&j).unwrap();
            let passes: Vec<[f64; 2]> = read_blocks(&posted_blocks(&plan, &j))
                .into_iter()
                .filter(|(g, _)| *g == 33)
                .map(|(_, p)| p)
                .collect();
            assert_eq!(passes.len(), 7, "{infeed}: {passes:?}");
            let last = passes[passes.len() - 1];
            for p in &passes {
                let still = p[0] - last[0];
                let off = (p[1] - last[1]).abs();
                assert!(
                    still >= -1e-4 && off <= still * 30f64.to_radians().tan() + 2e-4,
                    "{infeed}: pass {p:?} outside the form of the last {last:?}"
                );
            }
        }
        // Steeper than the flank: refused before any move, naming both
        // angles (before, 45 was released and cut the form away).
        for infeed in [30.5, 45.] {
            let error = plan_err(&thread_job(infeed));
            assert!(
                error.starts_with(&format!(
                    "thread: infeed_angle_deg {infeed} is steeper than the thread's flank, half the insert's 60 degree profile (30 degrees)"
                )),
                "{error}"
            );
        }
    }

    /// One grooving blade `depth_mm` deep (camlib's rectangle holder, as
    /// wide as the blade) and one operation of it, on the grooved shaft of
    /// `groove_job` with the bar already turned to radius 15.3.
    fn blade_job(depth_mm: f64, op: TurnOperation) -> TurningJob {
        let mut j = groove_job();
        j.stock.outer_radius_mm = 15.3;
        let mut setting = j.tools[1].clone();
        setting.tool.insert = Insert::Groove {
            width_mm: 2.,
            depth_mm,
        };
        rebuild_holder(&mut setting.tool, 2., 60., 0.);
        j.tools = vec![setting];
        j.operations = vec![op];
        j
    }

    #[test]
    fn a_blade_is_held_to_its_declared_depth() {
        // #491: a blade sent deeper than its declared depth breaks. The
        // rectangle holder follows the blade down its own kerf, so nothing
        // but the declared depth bounds it.
        let groove = TurnOperation::Groove {
            id: "groove".into(),
            tool: "groove3".into(),
            z_from_mm: -25.,
            z_to_mm: -28.,
            bottom_radius_mm: 12.,
            peck_mm: None,
            overlap_mm: 0.2,
            feed_mm_rev: 0.05,
            rpm: 800.,
            surface_speed_m_min: None,
        };
        let part_off = TurnOperation::PartOff {
            id: "part_off".into(),
            tool: "groove3".into(),
            z_mm: -40.,
            peck_mm: None,
            feed_mm_rev: 0.05,
            rpm: 800.,
            surface_speed_m_min: None,
        };
        // Between the bar's walls (radius 15.3): the groove's bottom at
        // radius 12, 3.3 deep; parting off to a nose radius past the axis,
        // 15.5 deep.
        for (op, needed) in [(groove, 3.3), (part_off, 15.5)] {
            let id = op.id().to_string();
            // A blade that reaches as deep is released; read back from the
            // posted program, its deepest feed ends that deep below the
            // bar and no deeper than the blade.
            let j = blade_job(needed, op.clone());
            let plan = plan(&j).unwrap();
            let blocks = read_blocks(&posted_blocks(&plan, &j));
            let deepest = blocks
                .iter()
                .filter(|(g, _)| *g == 1)
                .map(|(_, p)| p[0])
                .fold(f64::INFINITY, f64::min);
            let deep = 15.3 - deepest;
            assert!((deep - needed).abs() < 1e-3, "{id}: {deep} {blocks:?}");
            assert!(deep <= needed + 1e-3, "{id}: {deep}");
            // A blade 0.1 mm shorter is refused before any move, with the
            // depth asked and the blade's.
            let error = plan_err(&blade_job(needed - 0.1, op));
            assert!(
                error.starts_with(&format!("{id}: the blade would cut {needed:.3} mm deep"))
                    && error.contains(&format!("its insert's depth_mm is {}", needed - 0.1)),
                "{error}"
            );
        }
        // Face grooving: the ring r 4..7, 3 mm deep in the faced front.
        let face_groove = |depth_mm: f64| {
            let mut j = job();
            j.part.points = vec![[0., 0., 0.], [12., 0., 0.], [12., -40., 0.]];
            j.stock.z_max_mm = 0.;
            j.stock.outer_radius_mm = 12.;
            j.face_grooves = vec![FaceGroove {
                inner_radius_mm: 4.,
                outer_radius_mm: 7.,
                bottom_z_mm: -3.,
            }];
            j.tools = vec![TurnToolSetting {
                tool: test_tool(
                    "face_groove".into(),
                    Insert::FaceGroove {
                        width_mm: 2.,
                        depth_mm,
                    },
                    0.2,
                    TurnSide::Outer,
                    Hand::Right,
                    2.,
                    40.,
                    0.,
                ),
                number: 8,
                offset: 8,
                carriage_to_tip_mm: None,
            }];
            j.operations = vec![TurnOperation::FaceGroove {
                id: "fg".into(),
                tool: "face_groove".into(),
                inner_radius_mm: 4.,
                outer_radius_mm: 7.,
                bottom_z_mm: -3.,
                peck_mm: None,
                overlap_mm: 0.2,
                feed_mm_rev: 0.03,
                rpm: 600.,
                surface_speed_m_min: None,
            }];
            j
        };
        let j = face_groove(3.);
        let plan = plan(&j).unwrap();
        let blocks = read_blocks(&posted_blocks(&plan, &j));
        let deepest = blocks
            .iter()
            .filter(|(g, _)| *g == 1)
            .map(|(_, p)| p[1])
            .fold(f64::INFINITY, f64::min);
        assert!((0. - deepest - 3.).abs() < 1e-3, "{deepest} {blocks:?}");
        let error = plan_err(&face_groove(2.9));
        assert!(
            error.starts_with("fg: the blade would cut 3.000 mm deep")
                && error.contains("the face in hand stands at z 0.000"),
            "{error}"
        );
    }

    #[test]
    fn single_point_threading() {
        let mut j = job();
        j.tools.push(TurnToolSetting {
            tool: test_tool(
                "thread60".into(),
                Insert::Thread {
                    profile_angle_deg: 60.,
                    depth_mm: 3.,
                },
                0.1,
                TurnSide::Outer,
                Hand::Right,
                16.,
                60.,
                0.,
            ),
            number: 3,
            offset: 3,
            carriage_to_tip_mm: None,
        });
        j.operations.push(TurnOperation::Thread {
            id: "thread".into(),
            tool: "thread60".into(),
            // From the shoulder: passes cannot leave a stretch unthreaded.
            z_start_mm: -20.,
            z_end_mm: -38.,
            major_radius_mm: 15.,
            pitch_mm: 2.,
            depth_mm: 1.227,
            passes: 6,
            infeed_angle_deg: 29.5,
            spring_passes: 1,
            rpm: 600.,
            surface_speed_m_min: None,
        });
        let plan = plan(&j).unwrap();
        assert_eq!(plan.reports[3].passes, 7);
        // The replay of the posted passes checks them against the part with
        // its thread cut, as the planner does (#100): accepted, the same
        // stock; a first pass 1 mm deeper (past the 1.227 mm depth) is not.
        replay_threads(&j, &plan, 1.);
        // Starting a millimetre into the diameter is refused (the passes
        // would cut the stretch before it).
        let mut early = j.clone();
        if let Some(TurnOperation::Thread { z_start_mm, .. }) = early.operations.last_mut() {
            *z_start_mm = -21.;
        }
        assert!(plan_err(&early).contains("into the part"));
        let threads: Vec<&Motion> = plan
            .events
            .iter()
            .filter_map(|e| match e {
                Event::Motion { motion } if motion.kind == MoveKind::Thread => Some(motion),
                _ => None,
            })
            .collect();
        assert_eq!(threads.len(), 7);
        assert!(threads.iter().all(|m| m.feed_mm_min == Some(1200.)));
        // The crests stay (upper bound 15); the solid bound drops to the root.
        for (i, c) in plan.stock.cells().iter().enumerate() {
            let [z0, z1] = plan.stock.bin(i);
            if z0 >= -37. && z1 <= -25. {
                assert!((c.outer.upper_mm - 15.).abs() < 1e-6, "{z0} {c:?}");
                assert!(
                    (c.outer.lower_mm - (15. - 1.227)).abs() < 1e-6,
                    "{z0} {c:?}"
                );
            }
        }
    }

    /// The shaft of `job` (faced, roughed and finished) with `points` as
    /// its profile, then a 60 degree thread of pitch 2 and depth 1.227 from
    /// the shoulder at z -20 to z -38 at `major_radius_mm`.
    fn thread_over(points: Vec<[f64; 3]>, major_radius_mm: f64) -> TurningJob {
        let mut j = job();
        j.part.points = points;
        j.tools.push(TurnToolSetting {
            tool: test_tool(
                "thread60".into(),
                Insert::Thread {
                    profile_angle_deg: 60.,
                    depth_mm: 3.,
                },
                0.1,
                TurnSide::Outer,
                Hand::Right,
                16.,
                60.,
                0.,
            ),
            number: 3,
            offset: 3,
            carriage_to_tip_mm: None,
        });
        j.operations.push(TurnOperation::Thread {
            id: "thread".into(),
            tool: "thread60".into(),
            z_start_mm: -20.,
            z_end_mm: -38.,
            major_radius_mm,
            pitch_mm: 2.,
            depth_mm: 1.227,
            passes: 6,
            infeed_angle_deg: 29.5,
            spring_passes: 1,
            rpm: 600.,
            surface_speed_m_min: None,
        });
        j
    }

    #[test]
    fn a_thread_must_cut_the_work() {
        // #492. The independent check is the part's profile: the shaft is
        // finished to it (allowance 0) before the thread, so the thread's
        // root meets the stock exactly where the profile stands above it.
        // The shaft, its first 8 mm behind the shoulder at radius `front`.
        let shaft = |front: f64| {
            let mut points = vec![[0., 0., 0.], [10., 0., 0.], [10., -20., 0.]];
            if front != 15. {
                points.extend([[front, -20., 0.], [front, -28., 0.], [15., -28., 0.]]);
            } else {
                points.push([15., -20., 0.]);
            }
            points.push([15., -40., 0.]);
            points
        };
        // An M30 x 2 on the 30 mm diameter: cut over its whole length.
        let whole = thread_over(shaft(15.), 15.);
        let report = plan(&whole).unwrap().reports[3].clone();
        assert!(report.thread_uncut_z_mm.is_empty(), "{report:?}");
        // Its first 8 mm turned to diameter 26, below the root (diameter
        // 27.546): released, and the stretch it does not cut reported.
        let part = thread_over(shaft(13.), 15.);
        let report = plan(&part).unwrap().reports[3].clone();
        assert_eq!(report.thread_uncut_z_mm.len(), 1, "{report:?}");
        let [lo, hi] = report.thread_uncut_z_mm[0];
        // The profile is below the root from z -28 (the step's corner, a
        // stock bin either way) to the shoulder at -20.
        assert!((lo + 28.).abs() <= 0.25 + 1e-9 && hi == -20., "{lo} {hi}");
        // A major diameter of 34 on the 30 mm diameter: the root (diameter
        // 31.546) is above the stock everywhere. Before, released with no
        // finding: now refused before any move, with both diameters.
        let air = thread_over(shaft(15.), 17.);
        let error = plan_err(&air);
        assert!(
            error.starts_with("thread: the thread never touches the work: its major diameter is 34.000 and its deepest pass reaches diameter 31.546, but over z -38.000..-20.000 the stock in hand there is at most diameter 30.000"),
            "{error}"
        );
        // The finished stock the thread meets, read bin by bin, stands
        // nowhere above that root.
        let mut before = air.clone();
        before.operations.pop();
        let stock = plan(&before).unwrap().stock;
        for (i, c) in stock.cells().iter().enumerate() {
            let [z0, z1] = stock.bin(i);
            if z1 > -38. && z0 < -20. {
                assert!(c.outer.upper_mm <= 17. - 1.227, "{z0}: {c:?}");
            }
        }
    }

    #[test]
    fn drilling_on_the_axis_inside_the_bore() {
        let mut j = job();
        // A 10 mm hole 20 mm deep with a 118 degree point.
        let cone = 5. / 59f64.to_radians().tan();
        j.bore = Some(TurnProfile {
            points: vec![[5., 0., 0.], [5., -20., 0.], [0., -20. - cone, 0.]],
        });
        j.tools.push(TurnToolSetting {
            tool: test_tool(
                "drill10".into(),
                Insert::Drill {
                    diameter_mm: 10.,
                    point_angle_deg: 118.,
                    flute_length_mm: 40.,
                },
                0.,
                TurnSide::Outer,
                Hand::Right,
                30.,
                60.,
                0.,
            ),
            number: 4,
            offset: 4,
            carriage_to_tip_mm: None,
        });
        j.operations.truncate(1); // face
        j.operations.push(TurnOperation::Drill {
            id: "drill".into(),
            tool: "drill10".into(),
            depth_z_mm: -20. - cone,
            peck_mm: Some(6.),
            feed_mm_rev: 0.12,
            rpm: 900.,
            surface_speed_m_min: None,
        });
        let plan = plan(&j).unwrap();
        for (i, c) in plan.stock.cells().iter().enumerate() {
            let [z0, z1] = plan.stock.bin(i);
            if z0 >= -19.5 && z1 <= -0.5 {
                assert!(
                    (c.inner.lower_mm - 5.).abs() < 1e-9 && (c.inner.upper_mm - 5.).abs() < 1e-9,
                    "{z0} {c:?}"
                );
            }
            if z1 <= -20. - cone {
                assert_eq!(c.inner.upper_mm, 0., "{z0}");
            }
        }
        // Deeper than the bore: the point would cut the part.
        let mut deep = j.clone();
        if let Some(TurnOperation::Drill { depth_z_mm, .. }) = deep.operations.last_mut() {
            *depth_z_mm = -26.;
        }
        assert!(plan_err(&deep).contains("into the part"));
        // No bore declared: refused, naming what is missing.
        let mut none = j.clone();
        none.bore = None;
        assert!(plan_err(&none).contains("TurningJob.bore"));
    }

    /// A tube (8 mm bore) to bore out to a stepped hole: r 11 to 20 deep,
    /// r 9 behind it to 35.
    fn bore_job() -> TurningJob {
        let mut j = job();
        j.stock.z_max_mm = 0.;
        j.stock.bore_radius_mm = 8.;
        j.part.points = vec![[0., 0., 0.], [18., 0., 0.], [18., -40., 0.]];
        j.bore = Some(TurnProfile {
            points: vec![
                [11., 0., 0.],
                [11., -20., 0.],
                [9., -20., 0.],
                [9., -35., 0.],
            ],
        });
        j.tools.push(TurnToolSetting {
            tool: // A 10 mm bar, its top 1 mm under the nose center.
test_tool("bar".into(), Insert::iso_turning(55., 95., 6., 0.4).unwrap(), 0.4, TurnSide::Inner, Hand::Right, 10., 80., 1.),
            number: 5,
            offset: 5,
            carriage_to_tip_mm: None,
        });
        j.operations = vec![
            TurnOperation::BoreRough {
                id: "bore_rough".into(),
                tool: "bar".into(),
                depth_of_cut_mm: 1.5,
                allowance_mm: 0.2,
                z_end_mm: -34.,
                feed_mm_rev: 0.15,
                rpm: 1000.,
                surface_speed_m_min: None,
                retract_mm: 0.5,
            },
            TurnOperation::BoreFinish {
                id: "bore_finish".into(),
                tool: "bar".into(),
                allowance_mm: 0.,
                z_end_mm: -34.,
                feed_mm_rev: 0.08,
                rpm: 1200.,
                surface_speed_m_min: None,
                compensation: Default::default(),
            },
        ];
        j
    }

    fn inner_radius_is(plan: &TurnPlan, lo: f64, hi: f64, r: f64) {
        for (i, c) in plan.stock.cells().iter().enumerate() {
            let [z0, z1] = plan.stock.bin(i);
            if z0 >= lo && z1 <= hi {
                assert!(
                    (c.inner.lower_mm - r).abs() < 1e-6 && (c.inner.upper_mm - r).abs() < 1e-6,
                    "{z0}: {c:?} not {r}"
                );
            }
        }
    }

    /// #475: a bore with a thread relief (r 9.2 to z -15, a square relief
    /// out to r 10.5 from z -15 to -19, r 8 behind it), bored with an 80
    /// degree insert at 95 degrees: its trailing edge follows a bore that
    /// opens out toward the chuck at 5 degrees at most.
    fn relief_bore_job() -> TurningJob {
        let mut j = bore_job();
        j.stock.bore_radius_mm = 7.;
        j.bore = Some(TurnProfile {
            points: vec![
                [9.2, 0., 0.],
                [9.2, -15., 0.],
                [10.5, -15., 0.],
                [10.5, -19., 0.],
                [8., -19., 0.],
                [8., -35., 0.],
            ],
        });
        j.tools.last_mut().unwrap().tool = test_tool(
            "bar".into(),
            Insert::iso_turning(80., 95., 6., 0.4).unwrap(),
            0.4,
            TurnSide::Inner,
            Hand::Right,
            10.,
            80.,
            1.,
        );
        j
    }

    #[test]
    fn bore_follow_uses_the_minimum_of_the_moves_actually_cut() {
        let j = relief_bore_job();
        let tool = tool_geometry(&j.tools.last().unwrap().tool, j.controlled_point).unwrap();
        // Lower semicircle, from right to left. Its radial minimum is 8,
        // even though the two ends are at 9 and chord corners can be lower.
        let arc = Seg::Arc {
            a: [1., 9.],
            b: [-1., 9.],
            c: [0., 9.],
            sweep: -std::f64::consts::PI,
        };
        let line = Seg::Line {
            a: [-1., 9.],
            b: [-10., 2.],
        };
        let mut moves = vec![];
        let low = follow_bore("finish", &[arc, line], -2., 0.02, &tool, |s| {
            moves.push(s);
            Ok(())
        })
        .unwrap();
        assert_eq!(moves[0], arc);
        assert_eq!(low, 8.);
        assert_eq!(moves.last().unwrap().end()[0], -2.);
        // Ending inside the arc cuts it as chords. Only their prefix is
        // traversed: for this quarter, the radius decreases to the last tip.
        let low = follow_bore("finish", &[arc, line], 0.5, 0.02, &tool, |s| {
            moves.push(s);
            Ok(())
        })
        .unwrap();
        assert!(low > 8.);
        assert_eq!(moves.last().unwrap().end(), [0.5, low]);
    }

    #[test]
    fn bore_finishing_bridges_a_relief_its_insert_cannot_follow() {
        let j = relief_bore_job();
        let plan = plan(&j).unwrap();
        // Both walls finished to size, away from the relief.
        inner_radius_is(&plan, -14., -1., 9.2);
        inner_radius_is(&plan, -33.5, -20., 8.);
        let report = plan.reports.last().unwrap();
        assert!(report.min_part_clearance_mm >= -1e-3, "{report:?}");
        // The relief is left for another tool, and said.
        let left = &report.left_for_another_tool_z_mm;
        assert_eq!(left.len(), 1, "{left:?}");
        assert!(
            (left[0][0] + 19.).abs() < 1e-6 && (left[0][1] + 15.).abs() < 1e-6,
            "{left:?}"
        );
        // Over it: the nose rolls round the wall's corner (r 9.2, z -15)
        // until its path opens out at the trailing edge's 5 degrees, then
        // one straight feed at that angle to the relief's back face (the
        // tip is a nose radius outward and toward -z of the nose centre).
        let cuts = tips(&plan, "bore_finish", MoveKind::Cut);
        let bridge = cuts
            .iter()
            .find(|[a, b]| (b[1] + 19.).abs() < 1e-6 && a[1] > -16.)
            .unwrap_or_else(|| panic!("{cuts:?}"));
        let [a, b] = *bridge;
        let five = 5f64.to_radians();
        assert!(
            (a[0] - (9.2 + 0.4 * (1. - five.cos()))).abs() < 1e-6,
            "{bridge:?}"
        );
        assert!((a[1] + 15.4 + 0.4 * five.sin()).abs() < 1e-6, "{bridge:?}");
        let slope = (b[0] - a[0]) / (a[1] - b[1]);
        assert!((slope - five.tan()).abs() < 1e-6, "{bridge:?}");
        // Nowhere in the relief is the bore opened beyond that line.
        for (i, c) in plan.stock.cells().iter().enumerate() {
            let [z0, z1] = plan.stock.bin(i);
            if z0 >= -19. && z1 <= -15. {
                assert!(
                    c.inner.upper_mm <= 9.2 + (-15. - z0) * 5f64.to_radians().tan() + 1e-6,
                    "{z0}: {c:?}"
                );
            }
        }
        // A relief the insert follows (opening out at 3 degrees) is cut as
        // the path has it: nothing bridged, nothing left.
        let mut gentle = relief_bore_job();
        gentle.bore.as_mut().unwrap().points[2] = [9.2 + 4. * 3f64.to_radians().tan(), -19., 0.];
        gentle.bore.as_mut().unwrap().points.remove(3);
        let plan = self::plan(&gentle).unwrap();
        assert!(
            plan.reports
                .last()
                .unwrap()
                .left_for_another_tool_z_mm
                .is_empty()
        );
    }

    #[test]
    fn boring_roughs_and_finishes_a_stepped_bore() {
        let mut rough = bore_job();
        rough.operations.truncate(1);
        let plan = plan(&rough).unwrap();
        // Every diameter left at its allowance.
        inner_radius_is(&plan, -19., -1., 10.8);
        inner_radius_is(&plan, -33.5, -21., 8.8);
        assert!(plan.reports[0].passes >= 3);
        let plan = self::plan(&bore_job()).unwrap();
        inner_radius_is(&plan, -19., -1., 11.);
        inner_radius_is(&plan, -33.5, -21., 9.);
        assert!(
            plan.reports
                .iter()
                .all(|r| r.min_part_clearance_mm >= -1e-3)
        );
        // Too fat a bar for the hole: its far side hits the bore wall.
        let mut fat = bore_job();
        rebuild_holder(&mut fat.tools.last_mut().unwrap().tool, 17., 80., 1.);
        let err = plan_err(&fat);
        assert!(err.contains("holder"), "{err}");
        // Deeper than the bore: the insert would cut past its bottom.
        let mut deep = bore_job();
        if let Some(TurnOperation::BoreFinish { z_end_mm, .. }) = deep.operations.last_mut() {
            *z_end_mm = -36.;
        }
        assert!(plan_err(&deep).contains("into the part"));
        // A boring tool needs the bore and an open hole.
        let mut none = bore_job();
        none.bore = None;
        assert!(plan_err(&none).contains("TurningJob.bore"));
        let mut solid = bore_job();
        solid.stock.bore_radius_mm = 0.;
        assert!(plan_err(&solid).contains("no open hole"));
    }

    #[test]
    fn a_bore_diameter_followed_by_a_taper_is_roughed_in_steps() {
        // #426, inside: r 11 to 12 deep, a taper narrowing to r 9 over
        // 4 mm, then r 9. The pass at the large diameter's level ends where
        // the taper begins, not at its far end (which was refused as a cut
        // into the part).
        let mut j = bore_job();
        j.controlled_point = ControlledPoint::NoseCenter;
        j.bore = Some(TurnProfile {
            points: vec![
                [11., 0., 0.],
                [11., -12., 0.],
                [9., -16., 0.],
                [9., -35., 0.],
            ],
        });
        let mut rough = j.clone();
        rough.operations.truncate(1);
        let plan = plan(&rough).unwrap();
        // The nose (0.4 mm) and the allowance (0.2 mm) inside the bore.
        let offset = 0.6;
        let corner = -12. + offset * ((0.5_f64).atan() / 2.).tan();
        let (a, b) = ([-12., 11.], [-16., 9.]);
        let to_taper = |p: [f64; 2]| {
            let (d, w) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
            let t = ((w[0] * d[0] + w[1] * d[1]) / (d[0] * d[0] + d[1] * d[1])).clamp(0., 1.);
            (w[0] - t * d[0]).hypot(w[1] - t * d[1])
        };
        let mut ends = vec![];
        for e in &plan.events {
            if let Event::Motion { motion } = e
                && motion.kind == MoveKind::Cut
            {
                let (start, end) = (motion.curve.start(), motion.curve.end());
                assert_eq!(start[0], end[0], "{motion:?}");
                ends.push([end[2], end[0]]);
            }
        }
        let mut on_taper = 0;
        for &[z, r] in &ends {
            assert!(to_taper([z, r]) >= offset - 1e-6, "z {z} r {r}");
            if (r - 10.4).abs() < 1e-9 {
                assert!((z - corner).abs() < 1e-6, "z {z}, expected {corner}");
            } else if r > 8.4 + 1e-9 {
                assert!((to_taper([z, r]) - offset).abs() < 1e-6, "z {z} r {r}");
                on_taper += 1;
            }
        }
        assert!(ends.iter().any(|e| (e[1] - 10.4).abs() < 1e-9), "{ends:?}");
        assert!(on_taper >= 1, "{ends:?}");
        inner_radius_is(&plan, -11., -1., 10.8);
        inner_radius_is(&plan, -33.5, -17., 8.8);
        // Finished: both diameters at size.
        let plan = self::plan(&j).unwrap();
        inner_radius_is(&plan, -11., -1., 11.);
        inner_radius_is(&plan, -33.5, -17., 9.);
        assert!(
            plan.reports
                .iter()
                .all(|r| r.min_part_clearance_mm >= -1e-3)
        );
    }

    #[test]
    fn internal_threading_opens_the_roots_and_keeps_the_crests() {
        let mut j = bore_job();
        j.stock.bore_radius_mm = 11.;
        j.bore = Some(TurnProfile {
            points: vec![[11., 0., 0.], [11., -30., 0.]],
        });
        j.tools.push(TurnToolSetting {
            tool: test_tool(
                "thread_in".into(),
                Insert::Thread {
                    profile_angle_deg: 60.,
                    depth_mm: 2.,
                },
                0.1,
                TurnSide::Inner,
                Hand::Right,
                10.,
                80.,
                // The bar's top 2 mm under the nose: at the last pass (nose
                // at r 11.9) it stays clear of the 11 mm crests off the
                // centre plane too (#103).
                2.,
            ),
            number: 6,
            offset: 6,
            carriage_to_tip_mm: None,
        });
        // M24 x 1.5 internal, 20 mm long.
        j.operations = vec![TurnOperation::Thread {
            id: "thread".into(),
            tool: "thread_in".into(),
            z_start_mm: 0.,
            z_end_mm: -20.,
            major_radius_mm: 12.,
            pitch_mm: 1.5,
            depth_mm: 0.92,
            passes: 6,
            infeed_angle_deg: 29.5,
            spring_passes: 1,
            rpm: 500.,
            surface_speed_m_min: None,
        }];
        let plan = plan(&j).unwrap();
        assert_eq!(plan.reports[0].passes, 7);
        // Inside: deeper means outward, past the major radius (negative x
        // shift toward the axis would be shallower).
        replay_threads(&j, &plan, -1.);
        for (i, c) in plan.stock.cells().iter().enumerate() {
            let [z0, z1] = plan.stock.bin(i);
            if z0 >= -19. && z1 <= -1. {
                assert!((c.inner.lower_mm - 11.).abs() < 1e-6, "crests {z0} {c:?}");
                assert!((c.inner.upper_mm - 12.).abs() < 1e-6, "roots {z0} {c:?}");
            }
        }
        // Every pull-out goes toward the axis.
        let mut last = None;
        for e in &plan.events {
            if let Event::Motion { motion } = e {
                if last == Some(MoveKind::Thread) {
                    let c = &motion.curve;
                    assert!(c.end()[0] < c.start()[0]);
                }
                last = Some(motion.kind);
            }
        }
        // A thread deeper than the run-out allows hits the bore's bottom.
        let mut blind = j.clone();
        blind.bore = Some(TurnProfile {
            points: vec![[11., 0., 0.], [11., -20.2, 0.], [0., -20.2, 0.]],
        });
        assert!(plan_err(&blind).contains("into the part"));
    }

    #[test]
    fn constant_surface_speed_with_feed_per_revolution() {
        let mut j = job();
        j.feed_per_rev = true;
        for op in &mut j.operations {
            if let TurnOperation::Face {
                rpm,
                surface_speed_m_min,
                ..
            }
            | TurnOperation::Rough {
                rpm,
                surface_speed_m_min,
                ..
            }
            | TurnOperation::Finish {
                rpm,
                surface_speed_m_min,
                ..
            } = op
            {
                *rpm = 3000.;
                *surface_speed_m_min = Some(200.);
            }
        }
        let plan = plan(&j).unwrap();
        let program = Program {
            version: 1,
            id: "shaft".into(),
            revision: "1".into(),
            units: "mm".into(),
            tolerance_mm: 1e-5,
            frame: WorkFrame::identity(),
            initial_position_mm: [30., 0., 20.],
            tools: plan.tools.clone(),
            events: plan.events.clone(),
        };
        // The validator recomputes every feed bound from the curve.
        ProgramValidator::new(&program, None)
            .unwrap()
            .consume(&program.events)
            .unwrap();
        let css: Vec<_> = plan
            .events
            .iter()
            .filter(|e| matches!(e, Event::SurfaceSpeed { .. }))
            .collect();
        assert_eq!(css.len(), 1);
        let feeds: Vec<f64> = plan
            .events
            .iter()
            .filter_map(|e| match e {
                Event::FeedPerRev { mm_rev } => Some(*mm_rev),
                _ => None,
            })
            .collect();
        assert_eq!(feeds, vec![0.15, 0.25, 0.1]);
        // Facing reaches the axis: capped at 3000 rpm. A roughing pass at
        // nose radius v: 200 m/min at the nose center's least radius.
        let rpm_at = |r: f64| (200_000. / (std::f64::consts::TAU * r)).min(3000.);
        for e in &plan.events {
            if let Event::Motion { motion } = e
                && motion.kind == MoveKind::Cut
                && motion.operation == "rough"
            {
                let r = motion.curve.start()[0].min(motion.curve.end()[0]);
                let f = motion.feed_mm_min.unwrap();
                assert!((f - 0.25 * rpm_at(r)).abs() < 1e-9, "{r} {f}");
            }
        }
        // A feed that does not follow the spindle is refused.
        let mut events = plan.events.clone();
        for e in &mut events {
            if let Event::Motion { motion } = e
                && motion.kind == MoveKind::Cut
            {
                motion.feed_mm_min = Some(100.);
                break;
            }
        }
        let err = ProgramValidator::new(&program, None)
            .unwrap()
            .consume(&events)
            .err()
            .unwrap();
        assert!(err.contains("per-revolution"), "{err}");
        // CSS needs feeds per revolution.
        let mut per_minute = j.clone();
        per_minute.feed_per_rev = false;
        assert!(plan_err(&per_minute).contains("feed_per_rev"));
    }

    #[test]
    fn x_extent_of_lathe_arcs() {
        use crate::motion::{Plane, x_extent};
        // G18: from +Z toward +X. Center (x 10, z 0), radius 2, start at
        // +Z (x 10, z 2), a half turn through +X: x up to 12.
        let arc = Curve::Arc {
            start: [10., 0., 2.],
            end: [10., 0., -2.],
            center: [10., 0., 0.],
            sweep_rad: std::f64::consts::PI,
            plane: Plane::Xz,
        };
        let [lo, hi] = x_extent(&arc);
        assert!(
            (lo - 10.).abs() < 1e-12 && (hi - 12.).abs() < 1e-12,
            "{lo} {hi}"
        );
        let back = Curve::Arc {
            start: [10., 0., 2.],
            end: [10., 0., -2.],
            center: [10., 0., 0.],
            sweep_rad: -std::f64::consts::PI,
            plane: Plane::Xz,
        };
        let [lo, hi] = x_extent(&back);
        assert!(
            (lo - 8.).abs() < 1e-12 && (hi - 10.).abs() < 1e-12,
            "{lo} {hi}"
        );
    }

    #[test]
    fn internal_grooving_plunges_outward_from_the_open_hole() {
        let mut j = bore_job();
        // A 4 mm wide groove out to r 13 in the r 11 bore, 10 mm in.
        j.bore = Some(TurnProfile {
            points: vec![
                [11., 0., 0.],
                [11., -10., 0.],
                [13., -10., 0.],
                [13., -14., 0.],
                [11., -14., 0.],
                [11., -20., 0.],
                [9., -20., 0.],
                [9., -35., 0.],
            ],
        });
        j.tools.push(TurnToolSetting {
            tool: // A 10 mm bar, its top the blade's depth under the tip.
test_tool("groove_in".into(), Insert::Groove { width_mm: 3.,
                    depth_mm: 4. }, 0.2, TurnSide::Inner, Hand::Right, 10., 80., 4.),
            number: 7,
            offset: 7,
            carriage_to_tip_mm: None,
        });
        j.operations.truncate(1); // bore rough
        j.operations.push(TurnOperation::Groove {
            id: "groove".into(),
            tool: "groove_in".into(),
            z_from_mm: -10.,
            z_to_mm: -14.,
            bottom_radius_mm: 13.,
            peck_mm: Some(1.),
            overlap_mm: 0.2,
            feed_mm_rev: 0.04,
            rpm: 600.,
            surface_speed_m_min: None,
        });
        let plan = plan(&j).unwrap();
        assert_eq!(plan.reports[1].passes, 2);
        inner_radius_is(&plan, -13.75, -10.25, 13.);
        // Every plunge goes outward; the tool leaves along the axis.
        for e in &plan.events {
            if let Event::Motion { motion } = e
                && motion.kind == MoveKind::Plunge
                && motion.operation == "groove"
            {
                assert!(motion.curve.end()[0] > motion.curve.start()[0]);
            }
        }
        // A groove deeper than the bore's groove cuts the part.
        let mut deep = j.clone();
        if let Some(TurnOperation::Groove {
            bottom_radius_mm, ..
        }) = deep.operations.last_mut()
        {
            *bottom_radius_mm = 13.5;
        }
        assert!(plan_err(&deep).contains("into the part"));
        // The bar must clear the bore at the groove's bottom.
        let mut thick = j.clone();
        rebuild_holder(&mut thick.tools.last_mut().unwrap().tool, 10., 80., 1.);
        assert!(plan_err(&thick).contains("holder"));
    }

    /// The finish's axial cuts along a diameter, as posted: (x, z start, z end).
    fn finish_cuts(plan: &TurnPlan, op: &str) -> Vec<(f64, f64, f64)> {
        plan.events
            .iter()
            .filter_map(|e| match e {
                Event::Motion { motion }
                    if motion.operation == op
                        && motion.kind == MoveKind::Cut
                        && motion.curve.start()[0] == motion.curve.end()[0]
                        && (motion.curve.start()[2] - motion.curve.end()[2]).abs() > 1. =>
                {
                    Some((
                        motion.curve.start()[0],
                        motion.curve.start()[2],
                        motion.curve.end()[2],
                    ))
                }
                _ => None,
            })
            .collect()
    }

    #[test]
    fn programs_move_the_imaginary_tool_tip() {
        // Touched off on a diameter and a face: the finish along r 10 and
        // r 15 is posted at exactly those radii, starting at the face z.
        let plan = plan(&job()).unwrap();
        let cuts = finish_cuts(&plan, "finish");
        assert!(cuts.iter().any(|c| (c.0 - 10.).abs() < 1e-9), "{cuts:?}");
        assert!(cuts.iter().any(|c| (c.0 - 15.).abs() < 1e-9), "{cuts:?}");
        assert!(cuts.iter().all(|c| c.0 >= 10. - 1e-9));
        // A boring bar's tip is on the bore: r 11 and r 9.
        let plan = self::plan(&bore_job()).unwrap();
        let cuts = finish_cuts(&plan, "bore_finish");
        assert!(cuts.iter().any(|c| (c.0 - 11.).abs() < 1e-9), "{cuts:?}");
        assert!(cuts.iter().any(|c| (c.0 - 9.).abs() < 1e-9), "{cuts:?}");
        // Nose-center programs: the 0.8 mm nose center, 10.8 and 15.8.
        let mut j = job();
        j.controlled_point = ControlledPoint::NoseCenter;
        let plan = self::plan(&j).unwrap();
        let cuts = finish_cuts(&plan, "finish");
        assert!(cuts.iter().any(|c| (c.0 - 10.8).abs() < 1e-9), "{cuts:?}");
        // Both start and end at the start position: the controlled point.
        for plan in [self::plan(&job()).unwrap(), plan] {
            let motions: Vec<&Motion> = plan
                .events
                .iter()
                .filter_map(|e| match e {
                    Event::Motion { motion } => Some(motion),
                    _ => None,
                })
                .collect();
            assert_eq!(motions[0].curve.start(), [30., 0., 20.]);
            assert_eq!(motions.last().unwrap().curve.end(), [30., 0., 20.]);
        }
    }

    /// #170: a straight face grooving blade's outer side reaches out below
    /// the centre plane (√(r² + y²)), so the groove's outer wall needs that
    /// side's clearance, whatever the front's and the inner side's are.
    #[test]
    fn a_face_grooving_blade_is_checked_with_each_sides_clearance() {
        use crate::turning::body::BladeClearance;
        let job_with = |front: f64, sides: [f64; 2]| {
            let mut j = job();
            j.part.points = vec![[0., 0., 0.], [12., 0., 0.], [12., -40., 0.]];
            j.face_grooves = vec![FaceGroove {
                inner_radius_mm: 4.,
                outer_radius_mm: 7.,
                bottom_z_mm: -3.,
            }];
            let mut tool = test_tool(
                "face_groove".into(),
                Insert::FaceGroove {
                    width_mm: 2.,
                    depth_mm: 8.,
                },
                0.2,
                TurnSide::Outer,
                Hand::Right,
                2.,
                40.,
                0.,
            );
            // A straight blade 3 mm thick.
            let body = tool.body.as_mut().unwrap().insert.as_mut().unwrap();
            body.curved_for_diameter_mm = None;
            body.insert_clearance_deg = front.min(sides[0]).min(sides[1]);
            body.blade_clearance = Some(BladeClearance {
                front_deg: front,
                side_deg: sides,
            });
            j.tools.push(TurnToolSetting {
                tool,
                number: 8,
                offset: 8,
                carriage_to_tip_mm: None,
            });
            j.operations.truncate(1);
            j.operations.push(TurnOperation::FaceGroove {
                id: "fg".into(),
                tool: "face_groove".into(),
                inner_radius_mm: 4.,
                outer_radius_mm: 7.,
                bottom_z_mm: -3.,
                peck_mm: Some(1.),
                overlap_mm: 0.2,
                feed_mm_rev: 0.03,
                rpm: 600.,
                surface_speed_m_min: None,
            });
            j
        };
        // At the outer wall (r 7) a point 3 mm below the plane is clear of
        // it when its side has receded by 7 - √(7² - 3²) = 0.675 mm: at
        // least 12.7 degrees over 3 mm.
        let needed = ((7. - (49f64 - 9.).sqrt()) / 3.).atan().to_degrees();
        assert!(needed > 12.6 && needed < 12.8);
        // Outer side 15 degrees: planned, with no clearance at the front or
        // the inner side (they recede from their walls as they are).
        assert_eq!(plan(&job_with(0., [0., 15.])).unwrap().reports[1].passes, 2);
        // The same angles with the sides swapped: the outer side rubs.
        let e = plan_err(&job_with(0., [15., 0.]));
        assert!(
            e.contains("the blade's outer side flank, 0 degrees of clearance"),
            "{e}"
        );
        assert!(
            !e.contains("inner side") && !e.contains("front flank"),
            "{e}"
        );
        // A generous front does not help the side.
        let e = plan_err(&job_with(20., [15., 12.]));
        assert!(
            e.contains("the blade's outer side flank, 12 degrees of clearance"),
            "{e}"
        );
        assert!(plan(&job_with(20., [15., 13.])).is_ok());
    }

    #[test]
    fn face_grooving_plunges_axially_inside_the_declared_groove() {
        let mut j = job();
        // A 25 mm diameter shaft face with a ring groove r 4..7, 3 mm deep.
        j.part.points = vec![[0., 0., 0.], [12., 0., 0.], [12., -40., 0.]];
        j.face_grooves = vec![FaceGroove {
            inner_radius_mm: 4.,
            outer_radius_mm: 7.,
            bottom_z_mm: -3.,
        }];
        j.tools.push(TurnToolSetting {
            tool: test_tool(
                "face_groove".into(),
                Insert::FaceGroove {
                    width_mm: 2.,
                    depth_mm: 8.,
                },
                0.2,
                TurnSide::Outer,
                Hand::Right,
                2.,
                40.,
                0.,
            ),
            number: 8,
            offset: 8,
            carriage_to_tip_mm: None,
        });
        j.operations.truncate(1); // face
        j.operations.push(TurnOperation::FaceGroove {
            id: "fg".into(),
            tool: "face_groove".into(),
            inner_radius_mm: 4.,
            outer_radius_mm: 7.,
            bottom_z_mm: -3.,
            peck_mm: Some(1.),
            overlap_mm: 0.2,
            feed_mm_rev: 0.03,
            rpm: 600.,
            surface_speed_m_min: None,
        });
        let plan = plan(&j).unwrap();
        assert_eq!(plan.reports[1].passes, 2); // a 3 mm ring, a 2 mm blade
        // #468: the bar's end (z 2) was faced to z 0. Each plunge feeds from
        // one clearance in front of the face in hand, and its pecks count
        // from that face: every one ends in the material (before, they
        // counted from the clearance in front of the bar's end, and four
        // of seven were in air).
        let pecks = tips(&plan, "fg", MoveKind::Plunge);
        assert_eq!(pecks.len(), 6, "{pecks:?}");
        for plunge in pecks.chunks(3) {
            assert!(
                plunge[0][0][1] > 0. && plunge[0][0][1] <= j.clearance_mm + 1e-6,
                "{pecks:?}"
            );
            let ends: Vec<f64> = plunge.iter().map(|p| p[1][1]).collect();
            assert_eq!(ends, vec![-1., -2., -3.]);
        }
        // The material check finds the groove cut (only its corner radii left).
        let grooves = |stock: &TurnStock| {
            material_report(&j, stock).unwrap()["findings"]
                .as_array()
                .unwrap()
                .iter()
                .filter(|f| f["side"] == "face_groove")
                .count()
        };
        assert_eq!(grooves(&plan.stock), 0);
        // Without the grooving operation, the groove is reported uncut.
        let mut faced = j.clone();
        faced.operations.truncate(1);
        assert_eq!(
            grooves(
                &super::plan(&faced, &std::sync::atomic::AtomicBool::new(false))
                    .unwrap()
                    .stock
            ),
            1
        );
        // The ring is recorded removed: its volume no longer counts.
        let ring = std::f64::consts::PI * (7f64.powi(2) - 4f64.powi(2)) * 3.;
        let rings: f64 = plan
            .stock
            .rings()
            .iter()
            .map(|r| {
                std::f64::consts::PI * (r[3] * r[3] - r[2] * r[2]) * (r[1].min(0.) - r[0]).max(0.)
            })
            .sum();
        assert!(
            rings > 0.95 * ring && rings <= ring + 1e-6,
            "{rings} {ring}"
        );
        // Plunges are axial (constant radius) and go toward -z.
        for e in &plan.events {
            if let Event::Motion { motion } = e
                && motion.operation == "fg"
                && motion.kind == MoveKind::Plunge
            {
                let (a, b) = (motion.curve.start(), motion.curve.end());
                assert!(a[0] == b[0] && b[2] < a[2]);
            }
        }
        // Deeper than declared, or not declared: refused.
        let mut deep = j.clone();
        if let Some(TurnOperation::FaceGroove { bottom_z_mm, .. }) = deep.operations.last_mut() {
            *bottom_z_mm = -4.;
        }
        assert!(plan_err(&deep).contains("face_grooves"));
        let mut wide = j.clone();
        wide.face_grooves[0].outer_radius_mm = 7.5;
        assert!(plan_err(&wide).contains("face_grooves"));
        // A blade wider than the groove.
        let mut narrow = j.clone();
        narrow.face_grooves[0].outer_radius_mm = 5.;
        if let Some(TurnOperation::FaceGroove {
            outer_radius_mm, ..
        }) = narrow.operations.last_mut()
        {
            *outer_radius_mm = 5.;
        }
        assert!(plan_err(&narrow).contains("must fit"));
        // A face grooving insert in another operation is refused.
        let mut misuse = j.clone();
        misuse.operations[0] = TurnOperation::Face {
            id: "face".into(),
            tool: "face_groove".into(),
            z_mm: 0.,
            stepdown_mm: 0.4,
            feed_mm_rev: 0.1,
            rpm: 800.,
            surface_speed_m_min: None,
        };
        assert!(plan_err(&misuse).contains("face grooving"));
    }

    #[test]
    fn facing_deeper_than_the_nose_is_cut_by_the_edges() {
        let mut j = job();
        j.tools[0].tool = test_tool(
            "cnmg".into(),
            Insert::iso_turning(80., 95., 12., 0.4).unwrap(),
            0.4,
            TurnSide::Outer,
            Hand::Right,
            20.,
            100.,
            0.,
        );
        j.stock.z_max_mm = 3.;
        j.operations = vec![TurnOperation::Face {
            id: "face".into(),
            tool: "cnmg".into(),
            z_mm: 0.,
            stepdown_mm: 3.,
            feed_mm_rev: 0.15,
            rpm: 1200.,
            surface_speed_m_min: None,
        }];
        let plan = plan(&j).unwrap();
        assert_eq!(plan.reports[0].passes, 1);
        // The whole 3 mm is gone, not only the nose's 0.8 mm band.
        for (i, c) in plan.stock.cells().iter().enumerate() {
            if plan.stock.bin(i)[0] >= 0. {
                assert_eq!(c.outer.upper_mm, 0., "{i} {c:?}");
            }
        }
        // Deeper than the 12 mm cutting edge: what the edges cannot reach is
        // left, and the holder behind them would hit it.
        let mut deep = j.clone();
        deep.stock.z_max_mm = 15.;
        if let TurnOperation::Face { stepdown_mm, .. } = &mut deep.operations[0] {
            *stepdown_mm = 15.;
        }
        let err = plan_err(&deep);
        assert!(err.contains("holder") || err.contains("back"), "{err}");
    }

    #[test]
    fn a_face_refused_for_its_z_or_stepdown_says_which_and_the_limit() {
        // #478: one message covered three faults and gave no numbers.
        let with = |z: f64, step: f64| {
            let mut j = job();
            j.operations.truncate(1);
            if let TurnOperation::Face {
                z_mm, stepdown_mm, ..
            } = &mut j.operations[0]
            {
                *z_mm = z;
                *stepdown_mm = step;
            }
            j
        };
        let end = job().stock.z_max_mm;
        assert!(
            end > 0.,
            "the bar's end is in front of the part's face (z 0)"
        );
        // As it was: the part's own front face plans.
        assert!(plan(&with(0., 1.)).is_ok());
        // At or in front of the bar's end: nothing to face.
        for z in [end, end + 8.] {
            assert_eq!(
                plan_err(&with(z, 1.)),
                format!(
                    "face: z_mm {z} must be behind the stock's end (z {end}): there is no stock to face at or in front of it"
                )
            );
        }
        assert!(plan_err(&with(f64::NAN, 1.)).contains("must be behind the stock's end"));
        // Into the part (behind the jaws' face it is the chucking's refusal).
        for z in [-0.5, -40.] {
            assert_eq!(
                plan_err(&with(z, 1.)),
                format!(
                    "face: z_mm {z} is behind the part's front face (z 0): facing there would cut into the part"
                )
            );
        }
        // The stepdown.
        for step in [0., -1., f64::NAN] {
            assert_eq!(
                plan_err(&with(0., step)),
                format!("face: stepdown_mm {step} must be positive and finite")
            );
        }
    }

    #[test]
    fn wear_compensation_turns_on_over_the_entry_and_off_before_the_retract() {
        let mut j = job();
        if let TurnOperation::Finish { compensation, .. } = &mut j.operations[2] {
            *compensation = crate::contour::Compensation::Wear;
        }
        let plan = plan(&j).unwrap();
        let program = Program {
            version: 1,
            id: "shaft".into(),
            revision: "1".into(),
            units: "mm".into(),
            tolerance_mm: 1e-5,
            frame: WorkFrame::identity(),
            initial_position_mm: [30., 0., 20.],
            tools: plan.tools.clone(),
            events: plan.events.clone(),
        };
        // In-plane (XZ) motion while it is on: the validator accepts it.
        ProgramValidator::new(&program, None)
            .unwrap()
            .consume(&program.events)
            .unwrap();
        let sides: Vec<(usize, CompensationSide)> = plan
            .events
            .iter()
            .enumerate()
            .filter_map(|(i, e)| match e {
                Event::CutterCompensation { side, .. } => Some((i, *side)),
                _ => None,
            })
            .collect();
        assert_eq!(sides.len(), 2);
        assert_eq!(sides[0].1, CompensationSide::Right);
        assert_eq!(sides[1].1, CompensationSide::Off);
        let next = |i: usize| match &plan.events[i + 1] {
            Event::Motion { motion } => motion.kind,
            e => panic!("{e:?}"),
        };
        assert_eq!(next(sides[0].0), MoveKind::Plunge);
        assert_eq!(next(sides[1].0), MoveKind::Retract);
        // Inside: G41.
        let mut b = bore_job();
        if let Some(TurnOperation::BoreFinish { compensation, .. }) = b.operations.last_mut() {
            *compensation = crate::contour::Compensation::Wear;
        }
        let plan = self::plan(&b).unwrap();
        assert!(plan.events.iter().any(|e| matches!(
            e,
            Event::CutterCompensation {
                side: CompensationSide::Left,
                plane: crate::motion::Plane::Xz,
                amount_mm: None,
            }
        )));
    }

    fn plan_err(j: &TurningJob) -> String {
        plan(j).err().unwrap()
    }

    #[test]
    fn a_part_larger_than_its_stock_is_refused_with_the_radius_and_where() {
        // #482: only the z ranges were compared, so a bar thinner than the
        // part planned and posted. The fixture's part is radius 10 from z 0
        // to z -20 and radius 15 from there to z -40, in a bar of radius 20.
        let never = std::sync::atomic::AtomicBool::new(false);
        let new = |j: &TurningJob| TurnSession::new(j, &never).map(|_| ()).err();
        let bar = |radius: f64| {
            let mut j = job();
            j.stock.outer_radius_mm = radius;
            j
        };
        // As it was: a bar larger than the part, and one of the part's own
        // largest radius, plan.
        assert!(plan(&job()).is_ok());
        assert_eq!(new(&bar(15.)), None);
        // Thinner than the part: refused before any move, at the first
        // stretch where the part is more than the bar.
        for radius in [12., 8.] {
            assert_eq!(
                plan_err(&bar(radius)),
                format!(
                    "the part reaches radius 15 between z -40 and z -39.75, more than the stock's radius {radius} there: the part must lie within the stock; use stock at least as large as the part (outer_radius_mm), or correct where the part sits"
                )
            );
        }
        // Stock that is not a bar is compared stretch by stretch: one that
        // is the part's own radius everywhere passes; one thinner than the
        // part over the front 20 mm is refused there, though its largest
        // radius covers the part's.
        let stepped = |front: f64| {
            let mut j = bar(15.);
            j.stock.sections = vec![
                crate::turning::stock::TurnStockSection {
                    z_mm: [-60., -20.],
                    outer_mm: [15., 15.],
                    inner_mm: [0., 0.],
                },
                crate::turning::stock::TurnStockSection {
                    z_mm: [-20., 2.],
                    outer_mm: [front, front],
                    inner_mm: [0., 0.],
                },
            ];
            j
        };
        assert_eq!(new(&stepped(10.)), None);
        assert_eq!(
            new(&stepped(8.)).unwrap(),
            "the part reaches radius 10 between z -20 and z -19.75, more than the stock's radius 8 there: the part must lie within the stock; use stock at least as large as the part (outer_radius_mm), or correct where the part sits"
        );
        // Along z each fault is its own refusal, with both z values.
        let mut j = job();
        j.chuck_z_mm = -30.;
        assert_eq!(
            plan_err(&j),
            "the part's chuck-side end (z -40) is behind the chuck face (z -30): the part must lie in front of the chuck face; a part the jaws hold over part of its own length (a second chucking) declares that grip (TurningJob.grip)"
        );
        let mut j = job();
        j.stock.z_max_mm = -1.;
        assert_eq!(
            plan_err(&j),
            "the part's front face (z 0) is in front of the stock's end (z -1): the part must lie within the stock"
        );
        let mut j = job();
        j.stock.z_min_mm = -35.;
        j.chuck_z_mm = -45.;
        assert_eq!(
            plan_err(&j),
            "the part's chuck-side end (z -40) is behind the stock's end (z -35): the part must lie within the stock"
        );
    }

    #[test]
    fn a_profile_the_insert_cannot_follow_is_refused() {
        let mut j = job();
        // A 60 degree back taper behind a shoulder: the 80 degree insert's
        // trailing edge would cut it. The finish no longer follows it into
        // the part (#458): it bridges the taper at the trailing edge's 5
        // degrees. On the bar no rough has cleared, that bridge ends in
        // standing stock and its exit leads with the insert's back: still
        // refused, by that check.
        j.part.points = vec![
            [0., 0., 0.],
            [15., 0., 0.],
            [15., -10., 0.],
            [10., -13., 0.],
            [10., -40., 0.],
        ];
        j.operations.remove(1);
        j.operations.remove(0);
        let err = plan(&j).err().unwrap();
        assert!(
            err.starts_with("finish: the depth of cut reaches the insert's back"),
            "{err}"
        );
    }

    /// The shaft job turned with `insert` (nose radius `rn`) on camlib's
    /// rectangular holder.
    fn shaft_with(insert: Insert, rn: f64) -> TurningJob {
        let mut j = job();
        j.tools[0].tool = test_tool(
            "cnmg".into(),
            insert,
            rn,
            TurnSide::Outer,
            Hand::Right,
            20.,
            100.,
            0.,
        );
        j
    }

    #[test]
    fn round_and_trigon_inserts_profile_the_shaft_with_clearance() {
        // A round insert of 8 mm: its 4 mm nose fits the 5 mm shoulder.
        for code in ["RCMT0803M0", "WNMG080408", "CNMG120408"] {
            let (insert, rn) = Insert::iso_code(code, 95.).unwrap();
            // The passes end the clearance short of the chuck (for the nose
            // center): a nose larger than the default 2 mm needs more.
            let mut j = shaft_with(insert, rn);
            j.clearance_mm = rn + 1.;
            let plan = plan(&j).unwrap_or_else(|e| panic!("{code}: {e}"));
            assert!(
                plan.reports
                    .iter()
                    .all(|r| r.min_part_clearance_mm >= -1e-3),
                "{code}"
            );
            // Finished to size along both diameters, away from the inside
            // corner a nose of this radius cannot reach into.
            for (i, c) in plan.stock.cells().iter().enumerate() {
                let [z0, z1] = plan.stock.bin(i);
                if z0 >= -20. + rn + 1. && z1 <= -1.5 {
                    assert!(
                        (c.outer.upper_mm - 10.).abs() < 1e-6 && c.outer.lower_mm >= 10. - 1e-6,
                        "{code} {z0} {c:?}"
                    );
                }
                if z0 >= -38.5 && z1 <= -21.5 {
                    assert!(
                        (c.outer.upper_mm - 15.).abs() < 1e-6 && c.outer.lower_mm >= 15. - 1e-6,
                        "{code} {z0} {c:?}"
                    );
                }
            }
        }
    }

    /// `tool` with the size tolerance of its insert's ISO 1832 `code`.
    fn with_size_tolerance(mut tool: TurningTool, code: &str) -> TurningTool {
        let tolerance = crate::turning::size::iso_size_tolerance(code)
            .unwrap()
            .unwrap();
        tool.body
            .as_mut()
            .unwrap()
            .insert
            .as_mut()
            .unwrap()
            .size_tolerance = Some(tolerance);
        tool
    }
    /// A straight move of `tool`'s nose centre from (z, r) to (z, r), as the
    /// program's (the controlled point's) motion.
    fn nose_move(
        j: &TurningJob,
        tool: &str,
        kind: MoveKind,
        from: [f64; 2],
        to: [f64; 2],
    ) -> Motion {
        let setting = j.tools.iter().find(|t| t.tool.id == tool).unwrap();
        let t = tool_geometry(&setting.tool, j.controlled_point)
            .unwrap()
            .tip;
        Motion {
            id: 1,
            operation: "check".into(),
            tool: tool.into(),
            curve: Curve::Line {
                start: [from[1] + t[1], 0., from[0] + t[0]],
                end: [to[1] + t[1], 0., to[0] + t[0]],
            },
            kind,
            feed_mm_min: (kind != MoveKind::Rapid).then_some(100.),
        }
    }

    #[test]
    fn a_size_tolerance_leaves_the_cut_as_it_is() {
        // #113: the nose and the edges at it are where the tool is
        // measured, so they do not move with the insert's size: roughing
        // and finishing (the edge along the profile, the nose on it) plan
        // exactly as for the nominal insert, move for move.
        for (code, approach) in [
            ("CNMG120408", 95.),
            ("WNMG080408", 95.),
            ("DNMG150608", 93.),
            ("TNMG160408", 93.),
        ] {
            let (insert, rn) = Insert::iso_code(code, approach).unwrap();
            let mut j = shaft_with(insert, rn);
            j.clearance_mm = rn + 1.;
            let nominal = plan(&j).unwrap_or_else(|e| panic!("{code}: {e}"));
            j.tools[0].tool = with_size_tolerance(j.tools[0].tool.clone(), code);
            let sized = plan(&j).unwrap_or_else(|e| panic!("{code} with its tolerance: {e}"));
            assert_eq!(nominal.events, sized.events, "{code}");
            assert_eq!(nominal.stock.cells(), sized.stock.cells(), "{code}");
            // The body the checks used is larger: the far sides moved out,
            // the nose and its edges did not.
            let geometry = |t: &TurningTool| tool_geometry(t, j.controlled_point).unwrap();
            let mut plain = j.tools[0].tool.clone();
            plain
                .body
                .as_mut()
                .unwrap()
                .insert
                .as_mut()
                .unwrap()
                .size_tolerance = None;
            let (small, large) = (geometry(&plain), geometry(&j.tools[0].tool));
            let reach = |g: &ToolGeom, n: [f64; 2]| {
                g.insert
                    .iter()
                    .flatten()
                    .map(|p| p[0] * n[0] + p[1] * n[1])
                    .fold(f64::NEG_INFINITY, f64::max)
            };
            // (u, v) = (z, r): toward the chuck and toward the axis (the
            // nose's side) nothing grows; away from both the insert does.
            assert!((reach(&large, [-1., 0.]) - reach(&small, [-1., 0.])).abs() < 1e-9);
            assert!((reach(&large, [0., -1.]) - reach(&small, [0., -1.])).abs() < 1e-9);
            assert!(
                reach(&large, [1., 0.]) > reach(&small, [1., 0.]) + 0.04,
                "{code}"
            );
            assert!(
                reach(&large, [0., 1.]) > reach(&small, [0., 1.]) + 0.04,
                "{code}"
            );
            assert!(large.nominal_body.is_some() && small.nominal_body.is_none());
            // What certainly cuts: every straight side of the nominal
            // insert; with the tolerance, the two edges at the nose only,
            // each shorter (to where the least insert's edge ends), while
            // the largest insert's sides may cut.
            let length = |e: &[[f64; 2]; 2]| (e[1][0] - e[0][0]).hypot(e[1][1] - e[0][1]);
            let longest = small.edges.iter().map(length).fold(0., f64::max);
            assert!(small.possible.is_empty() && small.edges.len() >= 3);
            assert_eq!(large.edges.len(), 2, "{code}");
            assert!(
                large.edges.iter().all(|e| length(e) < longest - 0.04),
                "{code}"
            );
            assert_eq!(large.possible.len(), small.edges.len(), "{code}");
        }
    }

    #[test]
    fn the_largest_insert_of_a_size_tolerance_is_checked_in_a_bore() {
        // #113: a boring insert (CCMT060204, class M: d ±0.05, m ±0.08 mm)
        // passing down a finished bore that its nominal body just fits.
        // Relative to its measured nose its far corner may stand farther
        // across the bore: the largest insert of the tolerance is what is
        // checked, and it is refused where the nominal one clears.
        let code = "CCMT060204";
        let (insert, rn) = Insert::iso_code(code, 95.).unwrap();
        let nominal = test_tool(
            "bar".into(),
            insert,
            rn,
            TurnSide::Inner,
            Hand::Right,
            2.,
            60.,
            1.,
        );
        let sized = with_size_tolerance(nominal.clone(), code);
        // The nose centre 2 mm off the axis: the far side of the insert
        // lies across the axis. How far from the axis each body reaches
        // there (its vertices' radii; the checks use the same image).
        let center = 2.;
        let reach = |t: &TurningTool| {
            tool_geometry(t, ControlledPoint::Tip)
                .unwrap()
                .insert_body
                .iter()
                .flatten()
                .map(|p| (center + p[1]).hypot(p[2]))
                .fold(0., f64::max)
        };
        let (small, large) = (reach(&nominal), reach(&sized));
        assert!(large > small + 0.1, "{small} {large}");
        assert!(small > center + rn + 1., "the far side reaches farthest");
        let radius = (small + large) / 2.;
        let job = |tool: TurningTool| {
            let mut j = bore_job();
            j.stock.bore_radius_mm = radius;
            j.bore = Some(TurnProfile {
                points: vec![[radius, 0., 0.], [radius, -35., 0.]],
            });
            j.tools.pop();
            j.tools.push(TurnToolSetting {
                tool,
                number: 5,
                offset: 5,
                carriage_to_tip_mm: None,
            });
            j
        };
        let pass = |j: &TurningJob| {
            let mut replay = TurnReplay::new(j.clone()).unwrap();
            replay.motion(&nose_move(
                j,
                "bar",
                MoveKind::Rapid,
                [5., center],
                [-10., center],
            ))
        };
        pass(&job(nominal)).unwrap();
        let err = pass(&job(sized)).unwrap_err();
        assert!(err.contains("into the part"), "{err}");
        assert!(
            err.contains("at its nominal size the insert clears")
                && err.contains("inscribed circle ±0.05 mm, corner dimension m ±0.08 mm"),
            "{err}"
        );
    }

    #[test]
    fn the_largest_insert_of_a_size_tolerance_is_checked_against_the_part() {
        // #113, outside turning: a neck behind a flange (the flange's back
        // wall at z -5, to r 30), already open; a CNMG lowered into it
        // beside the wall. The side of the insert away from the nose
        // (toward +z) clears the wall at its nominal size; the largest
        // insert of class M (that side up to 0.247 mm farther from the
        // nose) does not, and is refused naming the tolerance.
        let code = "CNMG120408";
        let (insert, rn) = Insert::iso_code(code, 95.).unwrap();
        let mut j = shaft_with(insert, rn);
        j.stock.outer_radius_mm = 32.;
        j.part.points = vec![
            [0., 0., 0.],
            [30., 0., 0.],
            [30., -5., 0.],
            [10., -5., 0.],
            [10., -40., 0.],
        ];
        // The holder well above the flange.
        rebuild_holder(&mut j.tools[0].tool, 20., 100., 12.);
        let nominal = j.tools[0].tool.clone();
        let sized = with_size_tolerance(nominal.clone(), code);
        // How far toward +z of its nose centre each body reaches.
        let reach = |t: &TurningTool| {
            tool_geometry(t, ControlledPoint::Tip)
                .unwrap()
                .insert_body
                .iter()
                .flatten()
                .map(|p| p[0])
                .fold(f64::NEG_INFINITY, f64::max)
        };
        let (small, large) = (reach(&nominal), reach(&sized));
        // (Its far side 0.247 mm, its far corner, cut off square, more.)
        assert!(
            large - small > 0.24 && large - small < 0.35,
            "{small} {large}"
        );
        // The nose centre so that the wall lies between the two.
        let z = -5. - (small + large) / 2.;
        let lower = |tool: TurningTool| {
            let mut j = j.clone();
            j.tools[0].tool = tool;
            // The neck open from r 10.5 out, from z -35 to the wall.
            let mut stock = TurnStock::new(j.stock.clone()).unwrap();
            let slot = [[-35., 10.5], [-5., 10.5], [-5., 33.], [-35., 33.]];
            let changes = stock.preview_polygon(&slot, TurnSide::Outer, 0.);
            stock.apply(&changes).unwrap();
            let mut replay = TurnReplay::new(j.clone())
                .unwrap()
                .with_stock(stock)
                .unwrap();
            replay.motion(&nose_move(&j, "cnmg", MoveKind::Rapid, [z, 45.], [z, 12.]))
        };
        lower(nominal).unwrap();
        let err = lower(sized).unwrap_err();
        assert!(err.contains("into the part"), "{err}");
        assert!(
            err.contains("at its nominal size the insert clears")
                && err.contains("inscribed circle ±0.08 mm, corner dimension m ±0.13 mm"),
            "{err}"
        );
    }

    #[test]
    fn the_far_end_of_the_cutting_edge_is_where_the_least_insert_has_it() {
        // #113: an insert at the small end of its tolerance has its far
        // corner nearer the nose: a depth of cut the nominal insert's edge
        // just takes reaches that corner. The band the corner and the far
        // side can lie in must be clear of the stock when it leads.
        let code = "CNMG120408";
        let (insert, rn) = Insert::iso_code(code, 95.).unwrap();
        let mut j = shaft_with(insert, rn);
        j.part.points = vec![[0., 0., 0.], [5., 0., 0.], [5., -40., 0.]];
        let nominal = j.tools[0].tool.clone();
        let sized = with_size_tolerance(nominal.clone(), code);
        // The lowest point (toward the axis) of the parts of the insert
        // that lead, and must not, when it feeds toward the chuck.
        let lowest = |t: &TurningTool| {
            tool_geometry(t, ControlledPoint::Tip)
                .unwrap()
                .back
                .unwrap()
                .iter()
                .filter(|(_, normals)| normals.iter().any(|n| n[0] < 0.))
                .flat_map(|(piece, _)| piece.iter().map(|p| p[1]))
                .fold(f64::INFINITY, f64::min)
        };
        let (plain, least) = (lowest(&nominal), lowest(&sized));
        // The far corner of the least insert is about (0.13 sin 40 +
        // 0.08 (1 + sin 40)/2)/sin 80 = 0.15 mm nearer along the edge.
        assert!(
            plain - least > 0.1 && plain - least < 0.25,
            "{plain} {least}"
        );
        // The stock's diameter between the two.
        let center = j.stock.outer_radius_mm - (plain + least) / 2.;
        let cut = |tool: TurningTool| {
            let mut j = j.clone();
            j.tools[0].tool = tool;
            let mut replay = TurnReplay::new(j.clone()).unwrap();
            replay.motion(&nose_move(
                &j,
                "cnmg",
                MoveKind::Cut,
                [4., center],
                [-10., center],
            ))
        };
        cut(nominal).unwrap();
        let err = cut(sized).unwrap_err();
        assert!(err.contains("the insert's back"), "{err}");
    }

    #[test]
    fn a_size_tolerance_is_an_iso_form_outline_inserts() {
        let size = |tool: &mut TurningTool| {
            tool.body
                .as_mut()
                .unwrap()
                .insert
                .as_mut()
                .unwrap()
                .size_tolerance = Some(crate::turning::size::SizeTolerance {
                d_mm: 0.08,
                m_mm: 0.13,
            });
        };
        // A grooving blade, the wedge and a round insert: refused by name.
        let mut j = groove_job();
        let groove = j
            .tools
            .iter_mut()
            .find(|t| matches!(t.tool.insert, Insert::Groove { .. }))
            .unwrap();
        size(&mut groove.tool);
        assert!(plan_err(&j).contains("is an outline insert's"));
        let mut j = job();
        size(&mut j.tools[0].tool);
        assert!(plan_err(&j).contains("ISO 1832 form"));
        let (round, r) = Insert::iso_code("RCMT0803M0", 95.).unwrap();
        let mut j = shaft_with(round, r);
        size(&mut j.tools[0].tool);
        let error = plan_err(&j);
        assert!(
            error.contains("round insert") && error.contains("cutting nose radius"),
            "{error}"
        );
        // Zero tolerances: the insert as measured, exactly its outline.
        let (insert, rn) = Insert::iso_code("CNMG120408", 95.).unwrap();
        let mut j = shaft_with(insert, rn);
        j.clearance_mm = rn + 1.;
        let nominal = plan(&j).unwrap();
        j.tools[0]
            .tool
            .body
            .as_mut()
            .unwrap()
            .insert
            .as_mut()
            .unwrap()
            .size_tolerance = Some(crate::turning::size::SizeTolerance { d_mm: 0., m_mm: 0. });
        assert!(
            tool_geometry(&j.tools[0].tool, j.controlled_point)
                .unwrap()
                .nominal_body
                .is_none()
        );
        assert_eq!(plan(&j).unwrap().events, nominal.events);
        // Out of range.
        j.tools[0]
            .tool
            .body
            .as_mut()
            .unwrap()
            .insert
            .as_mut()
            .unwrap()
            .size_tolerance = Some(crate::turning::size::SizeTolerance {
            d_mm: -0.1,
            m_mm: 0.,
        });
        assert!(plan_err(&j).contains("0..1 mm"));
    }

    /// A holder whose head reaches `ahead` mm ahead of the nose (toward -z)
    /// at `above` mm above it (away from the axis), 30 mm long.
    fn head_ahead(ahead: f64, above: f64) -> Holder {
        let (x0, x1, z0, z1) = (above, above + 30., -ahead, 20.);
        Holder {
            outline: crate::turning::tool::Outline {
                start_mm: [x0, z0],
                segments: vec![
                    crate::turning::tool::Segment::Line { to_mm: [x1, z0] },
                    crate::turning::tool::Segment::Line { to_mm: [x1, z1] },
                    crate::turning::tool::Segment::Line { to_mm: [x0, z1] },
                    crate::turning::tool::Segment::Line { to_mm: [x0, z0] },
                ],
            },
            bar: None,
        }
    }

    #[test]
    fn a_holder_head_ahead_of_the_insert_is_caught() {
        // Roughing only, the stock already faced.
        // The stock ends at z -45: no uncut ring between the passes' end
        // (the chuck plus the clearance) and the chuck for a head to meet.
        let rough = |holder: Holder, chuck: f64| {
            let mut j = job();
            j.stock.z_max_mm = 0.;
            j.stock.z_min_mm = -45.;
            j.chuck_z_mm = chuck;
            j.operations
                .retain(|o| matches!(o, TurnOperation::Rough { .. }));
            j.tools[0].tool.holder = holder;
            j
        };
        // 1.5 mm ahead, clear of the stock ahead of each pass (2 mm above
        // the nose center, the passes 2 mm deep): the last pass under r 15
        // runs the head into the shoulder at z -20, below the part's r 15.
        let err = plan_err(&rough(head_ahead(1.5, 2.), -50.));
        assert!(err.contains("the holder would hit the part"), "{err}");
        // High enough for the shoulder, but 6 mm ahead: past the chuck face
        // (z -50) at the end of the outer passes (2 mm before it).
        let err = plan_err(&rough(head_ahead(6., 6.), -50.));
        assert!(err.contains("reach the chuck"), "{err}");
        // The same head 1.5 mm ahead clears both.
        plan(&rough(head_ahead(1.5, 6.), -50.)).unwrap();
    }

    #[test]
    fn a_boring_bar_outline_is_caught_in_a_small_bore() {
        // The boring job's 10 mm bar as a round bar under a small head.
        let bar = |diameter: f64| Holder {
            outline: crate::turning::tool::Outline {
                start_mm: [1., 0.5],
                segments: vec![
                    crate::turning::tool::Segment::Line { to_mm: [6., 0.5] },
                    crate::turning::tool::Segment::Line { to_mm: [6., 6.] },
                    crate::turning::tool::Segment::Line { to_mm: [1., 6.] },
                    crate::turning::tool::Segment::Line { to_mm: [1., 0.5] },
                ],
            },
            bar: Some(crate::turning::tool::Bar {
                diameter_mm: diameter,
                axis_x_mm: 1. + diameter / 2.,
                z_mm: [0., 80.],
            }),
        };
        let mut fits = bore_job();
        fits.tools.last_mut().unwrap().tool.holder = bar(10.);
        let fitted = plan(&fits).unwrap();
        assert!(
            fitted
                .reports
                .iter()
                .all(|r| r.min_holder_clearance_mm > 0.)
        );
        // A 17 mm bar does not fit the bore: its far side hits the wall.
        let mut fat = bore_job();
        fat.tools.last_mut().unwrap().tool.holder = bar(17.);
        let err = plan_err(&fat);
        assert!(err.contains("the holder would hit the part"), "{err}");
    }

    #[test]
    fn a_tool_without_a_holder_or_with_unknown_values_is_refused() {
        let tool = serde_json::to_value(&job().tools[0].tool).unwrap();
        let mut missing = tool.clone();
        missing.as_object_mut().unwrap().remove("holder");
        let err = serde_json::from_value::<TurningTool>(missing)
            .unwrap_err()
            .to_string();
        assert!(err.contains("missing field `holder`"), "{err}");
        let mut old = tool.clone();
        old.as_object_mut()
            .unwrap()
            .insert("holder_width_mm".into(), 20.into());
        assert!(serde_json::from_value::<TurningTool>(old).is_err());
        let mut no_nose = tool;
        no_nose.as_object_mut().unwrap().remove("nose_radius_mm");
        let err = serde_json::from_value::<TurningTool>(no_nose)
            .unwrap_err()
            .to_string();
        assert!(err.contains("missing field `nose_radius_mm`"), "{err}");
    }

    #[test]
    fn iso_wedge_outlines_keep_the_old_geometry() {
        // The wedge camlib has always modelled, exactly: the nose arc
        // circumscribed in 2 degree steps between the two edges' tangent
        // points, the edge ends at the edge length, the straight back.
        let t = test_tool(
            "t".into(),
            Insert::iso_turning(80., 95., 12., 0.8).unwrap(),
            0.8,
            TurnSide::Outer,
            Hand::Right,
            20.,
            100.,
            0.,
        );
        let s = t.shape().unwrap();
        let (major, minor) = (5f64, 85f64);
        let d = |a: f64| [a.to_radians().cos(), a.to_radians().sin()];
        let end = |a: f64, side: f64| {
            let (u, n) = (d(a), d(a + side * 90.));
            [0.8 * n[0] + 12. * u[0], 0.8 * n[1] + 12. * u[1]]
        };
        assert_eq!(s.insert[0], end(minor, 1.));
        assert_eq!(*s.insert.last().unwrap(), end(major, -1.));
        // 50 two-degree steps from 175 to 275 degrees: two tangent points
        // and 50 corners, plus the two edge ends.
        assert_eq!(s.insert.len(), 54);
        assert_eq!(s.edges.len(), 3);
        assert_eq!(s.back.as_ref().unwrap().len(), 1);
        // The holder starts at the insert's reach, 20 mm along z.
        let reach = s.insert.iter().map(|p| p[0]).fold(0., f64::max);
        assert_eq!(s.holder[0], [reach, 0.]);
        assert_eq!(s.holder[2], [reach + 100., 20.]);
    }

    /// A ball end (radius 6), a concave fillet (radius 3) into a shoulder
    /// and a sharp outer corner: (r, z, bulge).
    fn rounded_job() -> TurningJob {
        let b = std::f64::consts::FRAC_PI_8.tan();
        let mut j = job();
        j.part.points = vec![
            [0., 0., b],
            [6., -6., 0.],
            [6., -20., -b],
            [9., -23., 0.],
            [14., -23., 0.],
            [14., -40., 0.],
        ];
        j
    }
    /// The distance from (z, r) to `rounded_job`'s profile, from its
    /// drawing (nothing of the planner's).
    fn rounded_distance(z: f64, r: f64) -> f64 {
        let segment = |a: [f64; 2], b: [f64; 2]| {
            let (d, w) = ([b[0] - a[0], b[1] - a[1]], [z - a[0], r - a[1]]);
            let t = ((w[0] * d[0] + w[1] * d[1]) / (d[0] * d[0] + d[1] * d[1])).clamp(0., 1.);
            (w[0] - t * d[0]).hypot(w[1] - t * d[1])
        };
        // A quarter circle about c from angle a0 to a0 + 90 degrees
        // (angles from +z toward +r); its ends belong to the lines too.
        let quarter = |c: [f64; 2], radius: f64, a0: f64| {
            let a = (r - c[1]).atan2(z - c[0]);
            let within = (a - a0).rem_euclid(std::f64::consts::TAU) <= std::f64::consts::FRAC_PI_2;
            if within {
                ((z - c[0]).hypot(r - c[1]) - radius).abs()
            } else {
                f64::INFINITY
            }
        };
        [
            quarter([-6., 0.], 6., 0.),
            segment([-6., 6.], [-20., 6.]),
            quarter([-20., 9.], 3., std::f64::consts::PI),
            segment([-23., 9.], [-23., 14.]),
            segment([-23., 14.], [-40., 14.]),
            (z + 0.).hypot(r),
        ]
        .into_iter()
        .fold(f64::INFINITY, f64::min)
    }
    /// The finished radius of `rounded_job`'s part at z (the wall at z -23
    /// spans 9..14).
    fn rounded_radius(z: f64) -> f64 {
        if z > 0. {
            0.
        } else if z >= -6. {
            (36. - (z + 6.).powi(2)).sqrt()
        } else if z >= -20. {
            6.
        } else if z > -23. {
            9. - (9. - (z + 20.).powi(2)).sqrt()
        } else {
            14.
        }
    }
    fn arcs_of<'a>(plan: &'a TurnPlan, op: &str) -> Vec<&'a Motion> {
        plan.events
            .iter()
            .filter_map(|e| match e {
                Event::Motion { motion }
                    if motion.operation == op && matches!(motion.curve, Curve::Arc { .. }) =>
                {
                    Some(motion)
                }
                _ => None,
            })
            .collect()
    }
    /// Points along an XZ arc from its own words (G18: angles from +Z
    /// toward +X), as (z, x).
    fn arc_samples(curve: &Curve, n: usize) -> Vec<[f64; 2]> {
        let Curve::Arc {
            start,
            center,
            plane: Plane::Xz,
            sweep_rad,
            ..
        } = *curve
        else {
            panic!("not an XZ arc: {curve:?}")
        };
        let radius = (start[0] - center[0]).hypot(start[2] - center[2]);
        let a0 = (start[0] - center[0]).atan2(start[2] - center[2]);
        (0..=n)
            .map(|k| {
                let a = a0 + sweep_rad * k as f64 / n as f64;
                [center[2] + radius * a.cos(), center[0] + radius * a.sin()]
            })
            .collect()
    }

    #[test]
    fn finishing_follows_a_ball_end_a_fillet_and_a_corner_with_arcs() {
        use std::f64::consts::FRAC_PI_2;
        let mut j = rounded_job();
        // The program moves the nose center: the profile offset by rn.
        j.controlled_point = ControlledPoint::NoseCenter;
        let finished = plan(&j).unwrap();
        let arcs = arcs_of(&finished, "finish");
        // The ball end (rn outside it, G3), the fillet (rn inside it, G2)
        // and the nose rolling round the sharp corner at r 14 (G3).
        let shape: Vec<(f64, f64)> = arcs
            .iter()
            .map(|m| {
                let Curve::Arc {
                    start,
                    center,
                    sweep_rad,
                    ..
                } = m.curve
                else {
                    unreachable!()
                };
                (
                    (start[0] - center[0]).hypot(start[2] - center[2]),
                    sweep_rad,
                )
            })
            .collect();
        assert_eq!(shape.len(), 3, "{shape:?}");
        for (got, want) in shape
            .iter()
            .zip([(6.8, FRAC_PI_2), (2.2, -FRAC_PI_2), (0.8, FRAC_PI_2)])
        {
            assert!(
                (got.0 - want.0).abs() < 1e-9 && (got.1 - want.1).abs() < 1e-9,
                "{shape:?}"
            );
        }
        // Independently of the planner: every arc lies on the profile's
        // offset by the nose radius, end to end.
        for m in &arcs {
            assert_eq!(m.kind, MoveKind::Cut);
            let points = arc_samples(&m.curve, 200);
            let end = m.curve.end();
            let last = points[200];
            assert!((last[0] - end[2]).hypot(last[1] - end[0]) < 1e-9, "{m:?}");
            for p in points {
                let d = rounded_distance(p[0], p[1]);
                assert!((d - 0.8).abs() < 1e-9, "{p:?} is {d} from the profile");
            }
        }
        // Every finishing move joins the next, and the arcs replace the
        // chords: far fewer blocks than the chord chain of the same path.
        let moves: Vec<&Motion> = finished
            .events
            .iter()
            .filter_map(|e| match e {
                Event::Motion { motion } if motion.operation == "finish" => Some(motion),
                _ => None,
            })
            .collect();
        for w in moves.windows(2) {
            assert_eq!(w[0].curve.end(), w[1].curve.start());
        }
        let chords = chain(&j.part.offset(0.8).unwrap(), j.tolerance_mm / 4.).len();
        assert!(chords > 100 && moves.len() < 15, "{} {chords}", moves.len());
        // The stock, against the drawing: each bin's bounds enclose the
        // finished radius within the tolerance (nothing cut below it, all
        // of the allowance above it gone). The tolerance is a distance from
        // the surface: along z too, which matters where the surface is
        // steep (the ball's tip, the fillet's end at the wall).
        let tol = j.tolerance_mm;
        for (i, c) in finished.stock.cells().iter().enumerate() {
            let [za, zb] = finished.stock.bin(i);
            if za < -39. || zb > 0. {
                continue;
            }
            let mut at: Vec<f64> = [za - tol, za, zb, (zb + tol).min(0.)]
                .into_iter()
                .map(rounded_radius)
                .collect();
            if (za - tol..=zb + tol).contains(&-23.) {
                // The wall at z -23, from the fillet's end up.
                at.extend([9., 14.]);
            }
            let lo = at.iter().copied().fold(f64::INFINITY, f64::min);
            let hi = at.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            // Nothing below the surface beyond the move checks' guard.
            assert!(c.outer.lower_mm >= lo - 2. * tol, "{za} {zb} {c:?} {lo}");
            // Removal is certain per piece of a move (one nose position's
            // disc across the whole bin, as for chords): on a curved
            // surface it stays above the surface by up to the disc's rise
            // over half a bin.
            let half = j.stock.cell_mm / 2.;
            let rise = 0.8 - (0.64 - half * half).sqrt();
            assert!(c.outer.upper_mm <= hi + tol + rise, "{za} {zb} {c:?} {hi}");
        }
        let report = material_report(&j, &finished.stock).unwrap();
        assert_eq!(report["gouge"]["assessment"], "within_tolerance");
        assert_eq!(report["residual"]["definite_cells"], 0, "{report}");
        // The posted moves replayed (arcs through the same kernel) leave
        // exactly the planned stock.
        let mut replay = TurnReplay::new(j.clone()).unwrap();
        let mut stock = TurnStock::new(j.stock.clone()).unwrap();
        for e in &finished.events {
            if let Event::Motion { motion } = e {
                let d = replay.motion(motion).unwrap();
                stock.apply_move(&d.changes, &d.rings).unwrap();
            }
        }
        assert_eq!(stock.cells(), finished.stock.cells());
    }

    #[test]
    fn an_arc_of_the_imaginary_tip_is_the_nose_arc_translated() {
        let mut j = rounded_job();
        let tip = plan(&j).unwrap();
        j.controlled_point = ControlledPoint::NoseCenter;
        let nose = plan(&j).unwrap();
        let (tip, nose) = (arcs_of(&tip, "finish"), arcs_of(&nose, "finish"));
        assert_eq!(tip.len(), 3);
        for (t, n) in tip.iter().zip(&nose) {
            let (
                Curve::Arc {
                    start: ts,
                    end: te,
                    center: tc,
                    sweep_rad: tw,
                    ..
                },
                Curve::Arc {
                    start: ns,
                    end: ne,
                    center: nc,
                    sweep_rad: nw,
                    ..
                },
            ) = (&t.curve, &n.curve)
            else {
                unreachable!()
            };
            assert_eq!(tw, nw);
            // One nose radius toward the axis and toward -z.
            for (a, b) in [(ts, ns), (te, ne), (tc, nc)] {
                assert!((a[0] - (b[0] - 0.8)).abs() < 1e-12 && (a[2] - (b[2] - 0.8)).abs() < 1e-12);
                assert_eq!(a[1], 0.);
            }
        }
    }

    #[test]
    fn bore_finishing_rolls_round_a_step_with_an_arc() {
        let plan = plan(&bore_job()).unwrap();
        let arcs = arcs_of(&plan, "bore_finish");
        // The 0.4 mm nose round the step's corner (r 9, z -20); the tip is
        // one nose radius outward and toward -z of the nose center.
        assert_eq!(arcs.len(), 1, "{arcs:?}");
        let Curve::Arc {
            start,
            end,
            center,
            sweep_rad,
            ..
        } = arcs[0].curve
        else {
            unreachable!()
        };
        assert!((center[0] - 9.4).abs() < 1e-9 && (center[2] + 20.4).abs() < 1e-9);
        for p in [start, end] {
            assert!(((p[0] - center[0]).hypot(p[2] - center[2]) - 0.4).abs() < 1e-9);
        }
        // From the step's face round to the r 9 wall: a quarter turn.
        assert!((sweep_rad.abs() - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        for p in arc_samples(&arcs[0].curve, 50) {
            // Nose center: the tip less its offset; rn from the corner.
            let (z, r) = (p[0] + 0.4, p[1] - 0.4);
            assert!(((z + 20.).hypot(r - 9.) - 0.4).abs() < 1e-9, "{p:?}");
            assert!(r <= 9. + 1e-9 || z >= -20. - 1e-9);
        }
    }

    #[test]
    fn arcs_are_checked_like_the_chords_they_replace() {
        // A lathe arc is one nose cutting: never a rapid.
        let j = rounded_job();
        let mut replay = TurnReplay::new(j.clone()).unwrap();
        let tool = j.tools[0].tool.id.clone();
        let arc = |kind, start: [f64; 3], end: [f64; 3], center: [f64; 3], sweep_rad| Motion {
            id: 1,
            operation: "finish".into(),
            tool: tool.clone(),
            curve: Curve::Arc {
                start,
                end,
                center,
                plane: Plane::Xz,
                sweep_rad,
            },
            kind,
            feed_mm_min: Some(100.),
        };
        let quarter = std::f64::consts::FRAC_PI_2;
        let rapid = arc(
            MoveKind::Rapid,
            [25., 0., 10.],
            [27., 0., 8.],
            [25., 0., 8.],
            quarter,
        );
        assert!(replay.motion(&rapid).unwrap_err().contains("lathe arc"));
        // An arc whose ends are clear of the part but which bulges into it
        // (the tip from just above the r 14 diameter down to r 9.05 at
        // z -30 and back) is refused, and the stock is unchanged.
        let into = arc(
            MoveKind::Cut,
            [14.05, 0., -25.],
            [14.05, 0., -35.],
            [14.05, 0., -30.],
            -2. * quarter,
        );
        assert!(replay.motion(&into).unwrap_err().contains("into the part"));
        // An end off the arc's circle beyond the tolerance is refused.
        let open = arc(
            MoveKind::Cut,
            [25., 0., 10.],
            [27.1, 0., 8.],
            [25., 0., 8.],
            quarter,
        );
        assert!(
            replay
                .motion(&open)
                .unwrap_err()
                .contains("not on its circle")
        );
        assert_eq!(
            replay.stock.as_ref().unwrap().cells(),
            TurnStock::new(j.stock.clone()).unwrap().cells()
        );
    }

    #[test]
    fn the_certain_band_of_a_side_is_swept_by_the_arc() {
        // A straight side carried along an arc piece: every point of the
        // band claimed as certainly swept is on the side at some pose along
        // the arc (found by brute force, not by the band's own algebra).
        let (c, r) = ([1., -2.], 5.);
        let from = [c[0] + r * 0.3f64.cos(), c[1] + r * 0.3f64.sin()];
        let to = [c[0] + r * 0.9f64.cos(), c[1] + r * 0.9f64.sin()];
        // A coarse tolerance: pieces with a visible sagitta.
        let steps = arc_steps(from, to, c, 0.6, 0.2).unwrap();
        assert!(steps.len() >= 2 && steps[0].sag > 0.01, "{}", steps.len());
        let on_side = |e: &[[f64; 2]; 2], x: [f64; 2], a: f64| {
            // The distance from x to the side at the arc's pose at angle a.
            let p = [c[0] + r * a.cos(), c[1] + r * a.sin()];
            let (s, t) = (
                [e[0][0] + p[0], e[0][1] + p[1]],
                [e[1][0] + p[0], e[1][1] + p[1]],
            );
            let d = [t[0] - s[0], t[1] - s[1]];
            let k = (((x[0] - s[0]) * d[0] + (x[1] - s[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1]))
                .clamp(0., 1.);
            (x[0] - s[0] - k * d[0]).hypot(x[1] - s[1] - k * d[1])
        };
        let mut bands = 0;
        for e in [
            [[0.2, 0.1], [1.5, 2.]],
            [[-0.4, 0.3], [-2., 0.5]],
            [[0., 0.5], [0.3, 3.]],
        ] {
            for (k, step) in steps.iter().enumerate() {
                let Some(band) = certain_band(&e, &step.points, step.sag, step.slack) else {
                    continue;
                };
                bands += 1;
                let (a, b) = (
                    0.3 + 0.6 * k as f64 / steps.len() as f64,
                    0.3 + 0.6 * (k + 1) as f64 / steps.len() as f64,
                );
                // The band's corners and points inside it.
                let n = band.len();
                let centre = band.iter().fold([0., 0.], |m, p| {
                    [m[0] + p[0] / n as f64, m[1] + p[1] / n as f64]
                });
                let mut probes = band.clone();
                probes.extend(
                    band.iter()
                        .map(|p| [(p[0] + centre[0]) / 2., (p[1] + centre[1]) / 2.]),
                );
                for x in probes {
                    let nearest = (0..=20_000)
                        .map(|i| on_side(&e, x, a + (b - a) * i as f64 / 20_000.))
                        .fold(f64::INFINITY, f64::min);
                    assert!(nearest < 1e-4, "{e:?} piece {k}: {x:?} is {nearest} off");
                }
                // The side's own end carried along the chord is not swept
                // where the arc bulges away from it: the trim is needed.
                let chord_end = [
                    e[0][0] + (step.points[0][0] + step.points[2][0]) / 2.,
                    e[0][1] + (step.points[0][1] + step.points[2][1]) / 2.,
                ];
                let other_end = [
                    e[1][0] + (step.points[0][0] + step.points[2][0]) / 2.,
                    e[1][1] + (step.points[0][1] + step.points[2][1]) / 2.,
                ];
                let miss = [chord_end, other_end]
                    .into_iter()
                    .map(|x| {
                        (0..=20_000)
                            .map(|i| on_side(&e, x, a + (b - a) * i as f64 / 20_000.))
                            .fold(f64::INFINITY, f64::min)
                    })
                    .fold(0., f64::max);
                assert!(miss > 1e-3, "{e:?} piece {k}: {miss}");
            }
        }
        assert!(bands >= 4, "{bands}");
    }

    #[test]
    fn an_arc_read_back_with_rounded_words_is_checked_between_its_radii() {
        // The fillet of `rounded_job` as a controller reads it from words
        // rounded to 3 decimals in a way that leaves the end 0.8 um off the
        // start's circle: accepted within the tolerance (1 um), with the
        // stock bounds still enclosing the drawn surface.
        let mut j = rounded_job();
        j.controlled_point = ControlledPoint::NoseCenter;
        let finished = plan(&j).unwrap();
        let mut replay = TurnReplay::new(j.clone()).unwrap();
        let mut stock = TurnStock::new(j.stock.clone()).unwrap();
        let fillet = arcs_of(&finished, "finish")[1].id;
        let mut position: Option<[f64; 3]> = None;
        for e in &finished.events {
            let Event::Motion { motion } = e else {
                continue;
            };
            let mut m = motion.clone();
            // Keep the path continuous from a moved end.
            if let Some(p) = position.take() {
                match &mut m.curve {
                    Curve::Line { start, .. } | Curve::Arc { start, .. } => *start = p,
                    Curve::Helix { .. } => unreachable!(),
                }
            }
            if m.id == fillet {
                let Curve::Arc { end, .. } = &mut m.curve else {
                    unreachable!()
                };
                // Toward +z: the end's radius about the centre (r 9, z -20)
                // is 0.8 um less than the start's.
                end[2] += 0.0008;
                position = Some(*end);
            }
            let d = replay.motion(&m).unwrap();
            stock.apply_move(&d.changes, &d.rings).unwrap();
        }
        let tol = j.tolerance_mm;
        let mut differs = false;
        for (i, (c, planned)) in stock.cells().iter().zip(finished.stock.cells()).enumerate() {
            let [za, zb] = stock.bin(i);
            if za < -22.5 || zb > -20. {
                continue;
            }
            differs |= c != planned;
            // The fillet's bins: the bounds still enclose the surface the
            // planned arc leaves, and stay within the moved end's distance
            // of the planned bounds.
            let at = [za, zb].map(rounded_radius);
            assert!(c.outer.lower_mm <= at[0].min(at[1]) + 1e-9, "{za} {c:?}");
            assert!(
                c.outer.lower_mm >= planned.outer.lower_mm - 2. * tol,
                "{za} {c:?}"
            );
            assert!(
                c.outer.upper_mm >= planned.outer.upper_mm - 1e-12,
                "{za} {c:?}"
            );
            assert!(
                c.outer.upper_mm <= planned.outer.upper_mm + 2. * tol,
                "{za} {c:?}"
            );
        }
        assert!(differs);
        // Farther off than the tolerance, the arc is refused.
        let mut replay = TurnReplay::new(j.clone()).unwrap();
        let mut refused = false;
        for e in &finished.events {
            let Event::Motion { motion } = e else {
                continue;
            };
            let mut m = motion.clone();
            if m.id == fillet {
                let Curve::Arc { end, .. } = &mut m.curve else {
                    unreachable!()
                };
                end[2] += 0.002;
                assert!(replay.motion(&m).unwrap_err().contains("not on its circle"));
                refused = true;
                break;
            }
            replay.motion(&m).unwrap();
        }
        assert!(refused);
    }

    // Solid (one-piece) boring bars (#114).

    /// A Ø5.6 pilot hole to bore out to Ø6.5, 4 mm deep, with the tests'
    /// solid Ø5 bar (`side_clearance_deg` below its side cutting edge, the
    /// catalogue minimum bore `min_bore_mm`).
    fn solid_bar_job(side_clearance_deg: f64, min_bore_mm: f64) -> TurningJob {
        let mut j = bore_job();
        j.stock.bore_radius_mm = 2.8;
        j.bore = Some(TurnProfile {
            points: vec![
                [3.25, 0., 0.],
                [3.25, -4., 0.],
                [2.8, -4., 0.],
                [2.8, -35., 0.],
            ],
        });
        j.tools = vec![TurnToolSetting {
            tool: crate::turning::body::test_solid_bar(side_clearance_deg, min_bore_mm),
            number: 7,
            offset: 7,
            carriage_to_tip_mm: None,
        }];
        j.initial_position_mm = [0.5, 20.];
        j.controlled_point = ControlledPoint::NoseCenter;
        // Room to back off the wall inside a small bore.
        j.clearance_mm = 0.3;
        j.operations = vec![
            TurnOperation::BoreRough {
                id: "bore_rough".into(),
                tool: "solid".into(),
                depth_of_cut_mm: 0.2,
                allowance_mm: 0.05,
                z_end_mm: -3.5,
                feed_mm_rev: 0.03,
                rpm: 3000.,
                surface_speed_m_min: None,
                retract_mm: 0.1,
            },
            TurnOperation::BoreFinish {
                id: "bore_finish".into(),
                tool: "solid".into(),
                allowance_mm: 0.,
                z_end_mm: -3.5,
                feed_mm_rev: 0.02,
                rpm: 3000.,
                surface_speed_m_min: None,
                compensation: Default::default(),
            },
        ];
        j
    }

    #[test]
    fn a_solid_boring_bar_bores_where_a_prism_of_its_outline_is_refused() {
        let j = solid_bar_job(20., 5.5);
        let plan = plan(&j).unwrap();
        inner_radius_is(&plan, -3., -0.5, 3.25);
        // Independent of the planner and of the checked polytope: dense
        // points of the true head (the cylinder, the cutting face and the
        // ground faces themselves), carried along every planned move and
        // mapped to their radius, stay inside the finished bore.
        let samples = crate::turning::body::solid_head_samples(&j.tools[0].tool, 0.05);
        assert!(samples.len() > 100_000);
        let bore = |z: f64| {
            if z > 0. {
                f64::INFINITY
            } else if z >= -4. {
                3.25
            } else {
                2.8
            }
        };
        let (mut moves, mut cuts, mut nearest) = (0, 0, f64::INFINITY);
        for e in &plan.events {
            let Event::Motion { motion } = e else {
                continue;
            };
            let Curve::Line { start, end } = motion.curve else {
                panic!("a straight bore is bored with lines");
            };
            moves += 1;
            cuts += usize::from(motion.kind != MoveKind::Rapid);
            for k in 0..=20 {
                let t = k as f64 / 20.;
                // The nose center (the controlled point of this job): r, z.
                let (r, z) = (
                    start[0] + t * (end[0] - start[0]),
                    start[2] + t * (end[2] - start[2]),
                );
                for p in &samples {
                    // A boring tool is its drawing mirrored in x.
                    let radius = (r - p[0]).hypot(p[2]);
                    let wall = bore(z + p[1]).max(bore(z + p[1] + 1e-9));
                    assert!(
                        radius <= wall + 1e-9,
                        "move {}: {p:?} at r {radius} in a bore of {wall}",
                        motion.id
                    );
                    nearest = nearest.min(wall - radius);
                }
            }
        }
        assert!(moves > 10 && cuts >= 4, "{moves} {cuts}");
        // The finishing pass has the nose on the wall.
        assert!(nearest < 1e-6, "{nearest}");
        // The same head as #103 can describe it (a prism of its outline as
        // deep as the bar reaches below the face, clearance 0) is refused:
        // its full-width corner 2.5 mm below the face is outside the bore.
        let mut prism = j.clone();
        let tool = &mut prism.tools[0].tool;
        let body = tool.body.as_mut().unwrap();
        body.solid_bar = None;
        body.insert = Some(crate::turning::body::InsertBody {
            insert_thickness_mm: 2.5,
            insert_clearance_deg: 0.,
            rake_deg: 0.,
            inclination_deg: 0.,
            edge_deg: 90.,
            curved_for_diameter_mm: None,
            blade_clearance: None,
            size_tolerance: None,
        });
        let err = plan_err(&prism);
        assert!(
            err.contains("rub the stock") || err.contains("into the part"),
            "{err}"
        );
    }

    #[test]
    fn a_solid_boring_bar_is_held_to_its_minimum_bore_reach_and_geometry() {
        // The catalogue's minimum bore, where the geometry would pass: the
        // first roughing pass opens the Ø5.6 pilot to Ø6.0, below a
        // declared minimum of Ø6.2.
        let err = plan_err(&solid_bar_job(20., 6.2));
        assert!(
            err.contains("below its declared minimum bore of 6.2 mm") && err.contains("6.000"),
            "{err}"
        );
        // A bore below the minimum is refused for the premise: a Ø4.6
        // pilot to bore to Ø5.2, the first pass at Ø5.0.
        let mut small = solid_bar_job(20., 5.5);
        small.stock.bore_radius_mm = 2.3;
        small.bore = Some(TurnProfile {
            points: vec![[2.6, 0., 0.], [2.6, -40., 0.]],
        });
        let err = plan_err(&small);
        assert!(
            err.contains("below its declared minimum bore of 5.5 mm"),
            "{err}"
        );
        // The geometry is checked whatever the premises say: backing 2 mm
        // off the wall of the Ø6.5 bore puts the far side of the Ø5 round
        // into the opposite wall. (The finish's exit used to back off by the
        // setup's clearance and was refused here; it now backs off into the
        // room the bar has, #493, so a roughing retract the job declares
        // shows it.)
        let mut wide = solid_bar_job(20., 5.5);
        wide.clearance_mm = 2.;
        let exit = plan(&wide)
            .unwrap()
            .events
            .iter()
            .find_map(|e| match e {
                Event::Motion { motion }
                    if motion.operation == "bore_finish" && motion.kind == MoveKind::Retract =>
                {
                    Some(motion.curve.start()[0] - motion.curve.end()[0])
                }
                _ => None,
            })
            .unwrap();
        // Within the 1.5 mm the Ø5 bar has across the Ø6.5 bore.
        assert!(exit > 0.1 && exit < 1.5, "{exit}");
        if let TurnOperation::BoreRough { retract_mm, .. } = &mut wide.operations[0] {
            *retract_mm = 2.;
        }
        let err = plan_err(&wide);
        assert!(err.contains("bore_rough: the insert would cut"), "{err}");
        // A head that fouls: 7 degrees below the side edge clears a bore's
        // curvature down to Ø7.47 only. Declared for Ø5.5 it contradicts
        // itself; declared honestly (Ø7.6) it is refused in the Ø6.5 bore.
        let err = plan_err(&solid_bar_job(7., 5.5));
        assert!(err.contains("contradicts its head"), "{err}");
        let err = plan_err(&solid_bar_job(7., 7.6));
        assert!(
            err.contains("below its declared minimum bore of 7.6 mm"),
            "{err}"
        );
        // Deeper than the usable length (6 mm): refused for the reach.
        let mut deep = solid_bar_job(20., 5.5);
        deep.bore = Some(TurnProfile {
            points: vec![
                [3.25, 0., 0.],
                [3.25, -10., 0.],
                [2.8, -10., 0.],
                [2.8, -35., 0.],
            ],
        });
        for op in &mut deep.operations {
            if let TurnOperation::BoreRough { z_end_mm, .. }
            | TurnOperation::BoreFinish { z_end_mm, .. } = op
            {
                *z_end_mm = -7.;
            }
        }
        let err = plan_err(&deep);
        assert!(
            err.contains("beyond its declared maximum bore depth of 6 mm"),
            "{err}"
        );
        // Within it, the same bore is bored.
        for op in &mut deep.operations {
            if let TurnOperation::BoreRough { z_end_mm, .. }
            | TurnOperation::BoreFinish { z_end_mm, .. } = op
            {
                *z_end_mm = -5.5;
            }
        }
        plan(&deep).unwrap();
    }

    // Every part of the tool but its cutting face against the stock as it
    // is at each instant (#220).

    /// The first cut along -z longer than 10 mm of operation `op`: the
    /// stock as it finds it (the plan's recorded stock changes up to it)
    /// and the nose center's ends (z, r), for a job that moves the nose
    /// center.
    fn first_pass(j: &TurningJob, op: &str) -> (TurnStock, [f64; 2], [f64; 2]) {
        assert_eq!(j.controlled_point, ControlledPoint::NoseCenter);
        let never = std::sync::atomic::AtomicBool::new(false);
        let mut session = TurnSession::new(j, &never).unwrap();
        let mut stock = TurnStock::new(j.stock.clone()).unwrap();
        for (i, o) in j.operations.iter().enumerate() {
            session
                .operation(o, j.operations.get(i + 1).map(|o| o.tool()))
                .unwrap();
            let events = session.take_events();
            let deltas = session.take_deltas();
            let motions = events.iter().filter_map(|e| match e {
                Event::Motion { motion } => Some(motion),
                _ => None,
            });
            for (m, d) in motions.zip(&deltas) {
                assert_eq!(m.id, d.motion_id);
                let (a, b) = (m.curve.start(), m.curve.end());
                if m.operation == op && m.kind == MoveKind::Cut && a[0] == b[0] && a[2] - b[2] > 10.
                {
                    return (stock, [a[2], a[0]], [b[2], b[0]]);
                }
                stock.apply_move(&d.changes, &d.rings).unwrap();
            }
        }
        panic!("{op} has no pass");
    }

    /// Whether (z, radius) is inside material `stock` certainly holds, by
    /// more than `margin` (its bins' solid bounds).
    fn in_material(stock: &TurnStock, z: f64, radius: f64, margin: f64) -> bool {
        let spec = stock.spec();
        if z <= spec.z_min_mm + margin || z >= spec.z_max_mm - margin {
            return false;
        }
        let c = stock.cells()[((z - spec.z_min_mm) / spec.cell_mm) as usize];
        radius < c.outer.lower_mm - margin && radius > c.inner.upper_mm + margin
    }

    /// Roughing a plain r 15 shaft from faced r 20 stock, the passes running
    /// off the stock's far end (z -45; they end 2 mm before the chuck at
    /// z -50), the program moving the nose center.
    fn plain_rough() -> TurningJob {
        let mut j = job();
        j.stock.z_max_mm = 0.;
        j.stock.z_min_mm = -45.;
        j.part.points = vec![[0., 0., 0.], [15., 0., 0.], [15., -40., 0.]];
        j.operations
            .retain(|o| matches!(o, TurnOperation::Rough { .. }));
        j.controlled_point = ControlledPoint::NoseCenter;
        j
    }

    /// The insert's leading extreme along z from its nose center (tool
    /// frame): nothing of the cutting face is ever ahead of it.
    fn face_lead(tool: &TurningTool) -> f64 {
        tool.shape()
            .unwrap()
            .insert
            .iter()
            .map(|p| p[1])
            .fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn a_head_ahead_of_the_insert_meets_the_stock_its_pass_has_not_cut() {
        let with = |holder: Holder| {
            let mut j = plain_rough();
            j.tools[0].tool.holder = holder;
            j
        };
        // The first pass, from a plan with a head high above the stock.
        let (stock, from, to) = first_pass(&with(head_ahead(1.5, 6.)), "rough");
        assert!(from[1] == to[1] && from[0] > 0. && to[0] < -45.);
        // A head 1.5 mm ahead of the nose center whose underside is 0.2 mm
        // below the stock's r 20: it runs into the uncut bar ahead of the
        // insert. The pass leaves every bin it crosses cut (it runs off the
        // far end), so the stock after the move shows nothing.
        let above = 20. - from[1] - 0.2;
        assert!(above > 0.5, "{above}");
        let low = with(head_ahead(1.5, above));
        // Independent of the move checks: points of the head's leading
        // lower corner (on the centre plane, inside the holder's y range)
        // at instants of the pass. Each is ahead of everything the cutting
        // face has reached on this pass (the nose's front at -0.8 from its
        // center), where the stock is as the pass found it: solid to r 20.
        let lead = face_lead(&low.tools[0].tool);
        assert!((lead + 0.8).abs() < 1e-3, "{lead}");
        let mut inside = 0;
        for k in 1..20 {
            let z = from[0] + (to[0] - from[0]) * k as f64 / 20.;
            for (dz, dr) in [(-1.45, 0.03), (-1.2, 0.08), (-0.9, 0.01)] {
                assert!(dz < lead - 0.05);
                inside += usize::from(in_material(&stock, z + dz, from[1] + above + dr, 0.05));
            }
        }
        assert!(inside >= 45, "{inside}");
        let err = plan_err(&low);
        assert!(
            err.contains("rough: the holder would hit stock the cutting edge has not yet cut away")
                && err.contains(&format!("moving to r {:.3}, z {:.3}", to[1], to[0])),
            "{err}"
        );
        // 0.2 mm into the r 20 bar, less the guard.
        let depth: f64 = err
            .split_once(" (")
            .and_then(|(_, rest)| rest.split_once(" mm"))
            .unwrap()
            .0
            .parse()
            .unwrap();
        assert!((depth - (0.2 - low.tolerance_mm)).abs() < 1e-3, "{err}");
        // The same underside behind the insert follows it through the
        // space the pass has cut: admitted.
        plan(&with(head_ahead(-1., above))).unwrap();
    }

    #[test]
    fn a_heel_ahead_of_the_cutting_edge_rubs_however_deep_the_cut() {
        // A 3 mm insert with 7 degrees of clearance on a seat with rake:
        // rake turns the insert about its major edge (through the nose
        // center), which runs almost radially on this 95 degree tool, so
        // it moves the body below the edge along z. Positive rake beyond
        // the clearance puts the heel ahead of the edge, into the shoulder
        // the edge is about to cut. It reaches no deeper (radially) than
        // the nose does, which was the old check's measure.
        let seated = |rake: f64| {
            let mut j = plain_rough();
            let body = j.tools[0].tool.body.as_mut().unwrap();
            body.insert.as_mut().unwrap().rake_deg = rake;
            j
        };
        plan(&seated(0.)).unwrap();
        plan(&seated(-6.)).unwrap();
        let (stock, from, to) = first_pass(&seated(0.), "rough");
        let rubbing = seated(15.);
        // Independent of the move checks and of the body's pieces: points
        // of the insert's bottom below its straight major edge, from the
        // declared values (`InsertBody`: "negative rake tilts the face up
        // away from the edge (the flank below the edge backs off)"). With
        // e the edge's direction (5 degrees from +x toward +z), q across
        // it into the insert, the edge is the line -rn along q; `s` below
        // it the side has receded s·tan(clearance); the rake γ turns
        // (q, y) about e: q' = q·cos γ + y·sin γ, y' = -q·sin γ + y·cos γ.
        let (s, clearance, rake, rn, edge) = (
            3.,
            7f64.to_radians(),
            15f64.to_radians(),
            0.8,
            5f64.to_radians(),
        );
        let across = -rn + s * clearance.tan();
        let (q, y) = (
            across * rake.cos() - s * rake.sin(),
            -across * rake.sin() - s * rake.cos(),
        );
        // The backing off of a negative rake, by the same formula.
        assert!(across * (-rake).cos() - s * (-rake).sin() > across);
        let lead = face_lead(&rubbing.tools[0].tool);
        assert!((lead + rn).abs() < 1e-3, "{lead}");
        let mut inside = 0;
        for k in 1..20 {
            let nose_z = from[0] + (to[0] - from[0]) * k as f64 / 20.;
            for along in [0.1, 0.3, 0.5] {
                // Tool frame (x radial, z axial): along·e + q·(-sin, cos).
                let (x, z) = (
                    along * edge.cos() - q * edge.sin(),
                    along * edge.sin() + q * edge.cos(),
                );
                // Ahead of everything the face has reached on this pass.
                assert!(z < lead - 0.2, "{z}");
                let radius = (from[1] + x).hypot(y);
                inside += usize::from(in_material(&stock, nose_z + z, radius, 0.05));
            }
        }
        assert!(inside >= 45, "{inside}");
        let err = plan_err(&rubbing);
        assert!(
            err.contains("rough: the insert's body below its cutting face would rub the stock")
                && err.contains(&format!("moving to r {:.3}, z {:.3}", to[1], to[0])),
            "{err}"
        );
    }

    #[test]
    fn a_bar_follows_its_insert_through_the_bore_the_pass_opens() {
        // Rough a Ø16 hole out to Ø21.6 with a bar whose far side is at
        // r 8.3 on the first pass: outside the hole as the pass finds it,
        // inside the Ø19 the pass opens ahead of it.
        let mut j = bore_job();
        j.bore = Some(TurnProfile {
            points: vec![[11., 0., 0.], [11., -35., 0.]],
        });
        j.operations.truncate(1);
        j.controlled_point = ControlledPoint::NoseCenter;
        let (width, top, low, high) = (16.3, 1., -1.5, 1.);
        rebuild_holder(&mut j.tools.last_mut().unwrap().tool, width, 80., top);
        let rn = 0.4;
        // Independent of the move checks: the bar's far edge (its corners
        // across the centre plane) at instants of every move is in front of
        // the stock, inside the hole the move found, or - on a pass - behind
        // the nose inside the bore the nose has opened by then.
        let never = std::sync::atomic::AtomicBool::new(false);
        let mut session = TurnSession::new(&j, &never).unwrap();
        session.operation(&j.operations[0], None).unwrap();
        let mut stock = TurnStock::new(j.stock.clone()).unwrap();
        let (mut needed_the_cut, mut samples) = (0, 0);
        let events = session.take_events();
        let motions = events.iter().filter_map(|e| match e {
            Event::Motion { motion } => Some(motion),
            _ => None,
        });
        for (m, d) in motions.zip(session.take_deltas()) {
            let (a, b) = (m.curve.start(), m.curve.end());
            let pass = m.kind == MoveKind::Cut && a[0] == b[0] && b[2] < a[2];
            for k in 0..=50 {
                let t = k as f64 / 50.;
                let (r, z) = (a[0] + t * (b[0] - a[0]), a[2] + t * (b[2] - a[2]));
                for behind in [0., 0.7, 3., 20., 79.] {
                    for y in [low, 0., high] {
                        // A boring tool is its drawing mirrored in x.
                        let radius = (r - top - width).hypot(y);
                        let at = z + behind;
                        samples += 1;
                        let open = at >= 0.
                            || stock.envelope_at(at).is_none_or(|(bore, _)| radius <= bore);
                        if !open {
                            assert!(pass && radius <= r + rn - 0.1, "{m:?} {t} {behind} {y}");
                            needed_the_cut += 1;
                        }
                    }
                }
            }
            stock.apply_move(&d.changes, &d.rings).unwrap();
        }
        assert!(needed_the_cut > 100 && samples > 5 * needed_the_cut);
        // And a bar reaching 1 mm ahead of the nose center, 0.6 mm ahead
        // of the nose itself, is there before the cut: refused.
        let tool = &mut j.tools.last_mut().unwrap().tool;
        tool.holder = Holder {
            outline: crate::turning::tool::Outline {
                start_mm: [top, -1.],
                segments: vec![
                    crate::turning::tool::Segment::Line {
                        to_mm: [top + width, -1.],
                    },
                    crate::turning::tool::Segment::Line {
                        to_mm: [top + width, 80.],
                    },
                    crate::turning::tool::Segment::Line { to_mm: [top, 80.] },
                    crate::turning::tool::Segment::Line { to_mm: [top, -1.] },
                ],
            },
            bar: None,
        };
        let err = plan_err(&j);
        assert!(err.contains("the holder would hit"), "{err}");
    }

    /// The replay builds each tool's geometry once and reuses it (#214).
    mod replay_tool_geometry {
        use super::*;
        use crate::turning::model::testing::*;

        /// Jobs over every kind of tool geometry: outline inserts outside
        /// and in a bore, a drill, a grooving blade, a threading insert
        /// (its moves replayed against the part with the thread cut), arcs,
        /// an insert with a size tolerance (#113), a solid boring bar (#114)
        /// and a holder from a supplied model (#110).
        fn jobs() -> Vec<(&'static str, TurningJob)> {
            let mut thread = job();
            thread.tools.push(TurnToolSetting {
                tool: test_tool(
                    "thread60".into(),
                    Insert::Thread {
                        profile_angle_deg: 60.,
                        depth_mm: 3.,
                    },
                    0.1,
                    TurnSide::Outer,
                    Hand::Right,
                    16.,
                    60.,
                    0.,
                ),
                number: 3,
                offset: 3,
                carriage_to_tip_mm: None,
            });
            thread.operations.push(TurnOperation::Thread {
                id: "thread".into(),
                tool: "thread60".into(),
                z_start_mm: -20.,
                z_end_mm: -38.,
                major_radius_mm: 15.,
                pitch_mm: 2.,
                depth_mm: 1.227,
                passes: 6,
                infeed_angle_deg: 29.5,
                spring_passes: 1,
                rpm: 600.,
                surface_speed_m_min: None,
            });
            let code = "CNMG120408";
            let (insert, rn) = Insert::iso_code(code, 95.).unwrap();
            let mut sized = shaft_with(insert, rn);
            sized.clearance_mm = rn + 1.;
            sized.tools[0].tool = with_size_tolerance(sized.tools[0].tool.clone(), code);
            let mut modelled = job();
            let holder = tool_geometry(&modelled.tools[0].tool, modelled.controlled_point)
                .unwrap()
                .holder_body;
            let (lo, hi) = holder.iter().flatten().fold(
                ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]),
                |(lo, hi), p| {
                    (
                        std::array::from_fn(|k| lo[k].min(p[k])),
                        std::array::from_fn(|k| hi[k].max(p[k])),
                    )
                },
            );
            modelled.tools[0].tool.body.as_mut().unwrap().model =
                Some(model(box_mesh(lo, hi), 0., 0.5));
            vec![
                ("shaft", job()),
                ("bore", bore_job()),
                ("groove", groove_job()),
                ("thread", thread),
                ("arcs", rounded_job()),
                ("size tolerance", sized),
                ("solid bar", solid_bar_job(20., 5.5)),
                ("model body", modelled),
            ]
        }

        fn motions(plan: &TurnPlan) -> Vec<&Motion> {
            plan.events
                .iter()
                .filter_map(|e| match e {
                    Event::Motion { motion } => Some(motion),
                    _ => None,
                })
                .collect()
        }

        /// Everything a replayed move leaves, as bytes: its stock change or
        /// its refusal, the stock after it and the state the next move
        /// reads.
        fn outcome(result: &Result<TurnDelta, String>, replay: &TurnReplay) -> String {
            let stock = replay.stock.as_ref().unwrap();
            format!(
                "{} {} {} {:?} {:?}",
                match result {
                    Ok(delta) => serde_json::to_string(delta).unwrap(),
                    Err(refusal) => format!("refused: {refusal}"),
                },
                serde_json::to_string(stock.cells()).unwrap(),
                serde_json::to_string(stock.rings()).unwrap(),
                replay.last_cut,
                replay.last_thread
            )
        }

        /// A replay that has built no geometry yet, at `from`'s state: its
        /// next move builds the tool's geometry anew, as every move did
        /// before #214.
        fn rebuilt(j: &TurningJob, from: &TurnReplay) -> TurnReplay {
            let mut replay = TurnReplay::new(j.clone()).unwrap();
            replay.stock = from.stock.clone();
            replay.last_cut = from.last_cut;
            replay.last_thread = from.last_thread;
            replay
        }

        /// `motion` moved 3 mm toward the axis: into the part for most
        /// outside cuts.
        fn deeper(motion: &Motion) -> Motion {
            let mut deep = motion.clone();
            match &mut deep.curve {
                Curve::Line { start, end } => {
                    start[0] -= 3.;
                    end[0] -= 3.;
                }
                Curve::Arc {
                    start, end, center, ..
                } => {
                    start[0] -= 3.;
                    end[0] -= 3.;
                    center[0] -= 3.;
                }
                _ => panic!("lathe moves are lines and arcs"),
            }
            deep
        }

        #[test]
        fn the_replay_builds_each_tools_geometry_once() {
            for (name, j) in jobs() {
                let plan = plan(&j).unwrap_or_else(|e| panic!("{name}: {e}"));
                let motions = motions(&plan);
                let used: std::collections::BTreeSet<&str> =
                    motions.iter().map(|m| m.tool.as_str()).collect();
                let mut replay = TurnReplay::new(j.clone()).unwrap();
                let before = GEOMETRY_BUILDS.get();
                for motion in &motions {
                    // A move the checks may refuse builds nothing either
                    // (offered from this state, which is then put back).
                    let state = (replay.stock.clone(), replay.last_cut, replay.last_thread);
                    let _ = replay.motion(&deeper(motion));
                    (replay.stock, replay.last_cut, replay.last_thread) = state;
                    replay.motion(motion).unwrap();
                }
                let builds = GEOMETRY_BUILDS.get() - before;
                assert_eq!(builds, used.len(), "{name}: {} moves", motions.len());
                assert!(motions.len() > 10 * builds, "{name}");
            }
        }

        #[test]
        fn reused_geometry_replays_every_move_exactly_as_rebuilt_geometry() {
            let mut refused = 0;
            for (name, j) in jobs() {
                let plan = plan(&j).unwrap_or_else(|e| panic!("{name}: {e}"));
                let mut replay = TurnReplay::new(j.clone()).unwrap();
                for motion in motions(&plan) {
                    // A move the checks may refuse, from the same state: the
                    // same refusal, word for word, and the same state after.
                    let state = (replay.stock.clone(), replay.last_cut, replay.last_thread);
                    let deep = deeper(motion);
                    let mut reference = rebuilt(&j, &replay);
                    let expected = reference.motion(&deep);
                    let result = replay.motion(&deep);
                    refused += usize::from(result.is_err());
                    assert_eq!(
                        outcome(&result, &replay),
                        outcome(&expected, &reference),
                        "{name}: move {} moved 3 mm in",
                        motion.id
                    );
                    (replay.stock, replay.last_cut, replay.last_thread) = state;
                    // The planned move.
                    let mut reference = rebuilt(&j, &replay);
                    let expected = reference.motion(motion);
                    let result = replay.motion(motion);
                    assert!(result.is_ok(), "{name}: {result:?}");
                    assert_eq!(
                        outcome(&result, &replay),
                        outcome(&expected, &reference),
                        "{name}: move {}",
                        motion.id
                    );
                }
                let stock = replay.stock.as_ref().unwrap();
                assert_eq!(stock.cells(), plan.stock.cells(), "{name}");
                assert_eq!(stock.rings(), plan.stock.rings(), "{name}");
            }
            assert!(refused > 50, "{refused} refusals compared");
        }

        /// The replay's time per move with the geometry reused and built
        /// anew for every move, the moves alone timed, the least of 20
        /// replays each (run with --ignored --nocapture, in release).
        #[test]
        #[ignore = "measurement"]
        fn replay_time_per_move() {
            use std::time::{Duration, Instant};
            for (name, j) in jobs() {
                let plan = plan(&j).unwrap();
                let motions = motions(&plan);
                let (mut reused, mut anew) = (Duration::MAX, Duration::MAX);
                for _ in 0..20 {
                    let mut replay = TurnReplay::new(j.clone()).unwrap();
                    let started = Instant::now();
                    for motion in &motions {
                        replay.motion(motion).unwrap();
                    }
                    reused = reused.min(started.elapsed());
                    let mut replay = TurnReplay::new(j.clone()).unwrap();
                    let mut spent = Duration::ZERO;
                    for motion in &motions {
                        let mut next = rebuilt(&j, &replay);
                        let started = Instant::now();
                        next.motion(motion).unwrap();
                        spent += started.elapsed();
                        replay = next;
                    }
                    anew = anew.min(spent);
                }
                let moves = motions.len() as u32;
                println!(
                    "{name}: {moves} moves, per move {:?} reused, {:?} built anew ({:.2}x)",
                    reused / moves,
                    anew / moves,
                    anew.as_secs_f64() / reused.as_secs_f64()
                );
            }
        }
    }

    /// Tool bodies from supplied models (#110).
    mod model_bodies {
        use super::*;
        use crate::turning::model::{InsertCheck, ModelBody, testing::*};

        type V3 = [f64; 3];

        fn bounds(pieces: &[Vec<V3>]) -> (V3, V3) {
            pieces.iter().flatten().fold(
                ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]),
                |(lo, hi), p| {
                    (
                        std::array::from_fn(|k| lo[k].min(p[k])),
                        std::array::from_fn(|k| hi[k].max(p[k])),
                    )
                },
            )
        }
        fn geometry(tool: &TurningTool) -> ToolGeom {
            tool_geometry(tool, ControlledPoint::Tip).unwrap()
        }
        fn with_model(job: &TurningJob, index: usize, model: ModelBody) -> TurningJob {
            let mut j = job.clone();
            j.tools[index].tool.body.as_mut().unwrap().model = Some(model);
            j
        }
        /// The declared insert as a model would draw it: its outline on the
        /// cutting face, straight down by its thickness, moved by `shift`
        /// (u, v, y) and turned by `turn_deg` about y through the nose
        /// centre.
        fn insert_model(tool: &TurningTool, shift: V3, turn_deg: f64) -> Vec<[V3; 3]> {
            let face = &geometry(tool).insert;
            assert_eq!(face.len(), 1, "a convex insert");
            let s = tool
                .body
                .as_ref()
                .unwrap()
                .insert
                .as_ref()
                .unwrap()
                .insert_thickness_mm;
            let (sin, cos) = turn_deg.to_radians().sin_cos();
            prism(&face[0], -s, 0.)
                .into_iter()
                .map(|t| {
                    t.map(|p| {
                        [
                            p[0] * cos - p[1] * sin + shift[0],
                            p[0] * sin + p[1] * cos + shift[1],
                            p[2] + shift[2],
                        ]
                    })
                })
                .collect()
        }
        fn checked(body: Vec<[V3; 3]>, insert: Vec<[V3; 3]>) -> ModelBody {
            ModelBody {
                insert_check: InsertCheck::Model {
                    insert: surface(insert, 0.),
                    corner_region_mm: 2.,
                    position_tolerance_mm: 0.02,
                    nose_radius_tolerance_mm: 0.02,
                    edge_angle_tolerance_deg: 0.25,
                },
                ..model(body, 0., 0.5)
            }
        }

        #[test]
        fn a_model_filling_a_concave_insert_notch_is_refused() {
            let j = groove_job();
            let mut tool = j.tools[1].tool.clone();
            let (lo, hi) = bounds(&geometry(&tool).holder_body);
            let model = checked(box_mesh(lo, hi), insert_model(&tool, [0.; 3], 0.));
            tool.body.as_mut().unwrap().model = Some(model);
            validate_tool(&tool).unwrap();
            // The solid model and this notched declaration have the same
            // convex hull and the same reference corner. The missing
            // rectangle is 2 mm wide by 1 mm deep, far beyond the tolerances.
            tool.insert = serde_json::from_value(serde_json::json!({
                "kind": "outline",
                "outline": {"start_mm": [22., 1.8], "segments": [
                    {"kind":"line", "to_mm":[22., -0.2]},
                    {"kind":"line", "to_mm":[0., -0.2]},
                    {"kind":"arc", "center_mm":[0., 0.], "radius_mm":0.2,
                        "start_deg":270., "end_deg":180.},
                    {"kind":"line", "to_mm":[-0.2, 1.6]},
                    {"kind":"arc", "center_mm":[0., 1.6], "radius_mm":0.2,
                        "start_deg":180., "end_deg":90.},
                    {"kind":"line", "to_mm":[10., 1.8]},
                    {"kind":"line", "to_mm":[10., 0.8]},
                    {"kind":"line", "to_mm":[12., 0.8]},
                    {"kind":"line", "to_mm":[12., 1.8]},
                    {"kind":"line", "to_mm":[22., 1.8]}
                ]},
                "corner":2, "cutting":[1, 2, 3, 4, 5],
                "programming_point_mm":[-0.2, -0.2]
            }))
            .unwrap();
            tool.validate().unwrap();
            let error = validate_tool(&tool).unwrap_err();
            assert!(
                error.contains("nonconvex") && error.contains("not supported"),
                "{error}"
            );
            let mut rejected = j;
            rejected.tools[1].tool = tool;
            assert!(plan(&rejected).err().unwrap().contains("nonconvex"));
        }

        #[test]
        fn a_fused_insert_is_refused_before_any_move() {
            let j = job();
            let tool = &j.tools[0].tool;
            let (lo, hi) = bounds(&geometry(tool).holder_body);
            let insert = insert_model(tool, [0.; 3], 0.);
            let mut fused = box_mesh(lo, hi);
            fused.extend(insert.clone());
            for model in [checked(fused.clone(), insert), model(fused, 0., 0.5)] {
                let j = with_model(&j, 0, model);
                let error = validate_tool(&j.tools[0].tool).unwrap_err();
                assert!(
                    error.contains("body enclosure includes the insert") && error.contains("split"),
                    "{error}"
                );
                assert!(plan(&j).err().unwrap().contains("split"));
            }
        }

        #[test]
        fn a_model_equal_to_the_holder_gives_the_same_checks() {
            // Inside a bore and outside: the built-in holder's own box as a
            // mesh, with the insert's model for the cross-check.
            for (job, index) in [(bore_job(), 1), (job(), 0)] {
                let tool = &job.tools[index].tool;
                let (lo, hi) = bounds(&geometry(tool).holder_body);
                let modelled = with_model(
                    &job,
                    index,
                    checked(box_mesh(lo, hi), insert_model(tool, [0.; 3], 0.)),
                );
                let (a, b) = (plan(&job).unwrap(), plan(&modelled).unwrap());
                assert_eq!(a.events.len(), b.events.len());
                for (r, s) in a.reports.iter().zip(&b.reports) {
                    assert!(
                        (r.min_holder_clearance_mm - s.min_holder_clearance_mm).abs() < 1e-9
                            && r.min_part_clearance_mm == s.min_part_clearance_mm,
                        "{}: {} {}",
                        r.id,
                        r.min_holder_clearance_mm,
                        s.min_holder_clearance_mm
                    );
                }
                assert_eq!(
                    serde_json::to_value(a.stock.cells()).unwrap(),
                    serde_json::to_value(b.stock.cells()).unwrap()
                );
                // The tool survives its JSON form.
                let tool = &modelled.tools[index].tool;
                let back: TurningTool =
                    serde_json::from_value(serde_json::to_value(tool).unwrap()).unwrap();
                assert!(back == *tool);
            }
        }

        #[test]
        fn a_misplaced_or_different_model_is_refused_before_any_move() {
            let job = bore_job();
            let tool = &job.tools[1].tool;
            let (lo, hi) = bounds(&geometry(tool).holder_body);
            let refused = |shift: V3, turn: f64| {
                let j = with_model(
                    &job,
                    1,
                    checked(box_mesh(lo, hi), insert_model(tool, shift, turn)),
                );
                plan(&j).err().unwrap_or_default()
            };
            assert_eq!(refused([0.; 3], 0.), "");
            // Within the declared tolerance.
            assert_eq!(refused([0.005, -0.005, 0.005], 0.1), "");
            // Half a millimetre off the declared nose, along each axis.
            for shift in [[0.5, 0., 0.], [0., 0.5, 0.], [0., 0., 0.5], [0., -0.5, 0.]] {
                let err = refused(shift, 0.);
                assert!(
                    err.contains("cutting corner is") && err.contains("misplaced"),
                    "{shift:?}: {err}"
                );
            }
            // Turned about the nose: its edges run off the declared ones.
            let err = refused([0.; 3], 2.);
            assert!(
                err.contains("degrees off the declared insert's edge"),
                "{err}"
            );
            // Another insert: a 0.8 mm nose where 0.4 is declared, about the
            // same centre.
            let mut other = tool.clone();
            other.insert = Insert::iso_turning(55., 95., 6., 0.8).unwrap();
            other.nose_radius_mm = 0.8;
            let j = with_model(
                &job,
                1,
                checked(box_mesh(lo, hi), insert_model(&other, [0.; 3], 0.)),
            );
            let err = plan_err(&j);
            assert!(err.contains("nose radius measures 0.8"), "{err}");
            // The body's mesh must be closed; the insert's too.
            let mut open = box_mesh(lo, hi);
            open.truncate(10);
            let j = with_model(&job, 1, checked(open, insert_model(tool, [0.; 3], 0.)));
            assert!(plan_err(&j).contains("not a closed surface"));
            // A model of nothing near the nose.
            let err = refused([40., 0., 0.], 0.);
            assert!(err.contains("has nothing within corner_region_mm"), "{err}");
        }

        #[test]
        fn the_cross_check_covers_round_and_sharp_inserts() {
            let mut tool = job().tools[0].tool.clone();
            tool.insert = Insert::Outline {
                outline: super::super::super::tool::Outline {
                    start_mm: [1., 0.],
                    segments: vec![super::super::super::tool::Segment::Arc {
                        center_mm: [0., 0.],
                        radius_mm: 1.,
                        start_deg: 0.,
                        end_deg: 360.,
                    }],
                },
                corner: 0,
                cutting: vec![0],
                programming_point_mm: [-1., -1.],
            };
            tool.nose_radius_mm = 1.;
            let original = tool.clone();
            for shift in [[0.; 3], [0.5, 0., 0.], [0., 0., 0.5]] {
                tool.body.as_mut().unwrap().model = Some(checked(
                    box_mesh([2., 3., -3.], [4., 5., 0.]),
                    insert_model(&original, shift, 0.),
                ));
                let result = validate_tool(&tool);
                if shift == [0.; 3] {
                    result.unwrap();
                } else {
                    assert!(result.unwrap_err().contains("cutting corner"));
                }
            }
            tool.body.as_mut().unwrap().model = None;
            tool.insert = Insert::iso_turning(80., 95., 12., 0.).unwrap();
            tool.nose_radius_mm = 0.;
            let insert = insert_model(&tool, [0.; 3], 0.);
            tool.body.as_mut().unwrap().model =
                Some(checked(box_mesh([2., 3., -3.], [4., 5., 0.]), insert));
            validate_tool(&tool).unwrap();
            let mut misplaced = tool.clone();
            misplaced.body.as_mut().unwrap().model = None;
            let wrong = insert_model(&misplaced, [0.5, 0., 0.], 0.);
            misplaced.body.as_mut().unwrap().model =
                Some(checked(box_mesh([2., 3., -3.], [4., 5., 0.]), wrong));
            assert!(
                validate_tool(&misplaced)
                    .unwrap_err()
                    .contains("cutting corner")
            );
            tool.body
                .as_mut()
                .unwrap()
                .model
                .as_mut()
                .unwrap()
                .insert_check = InsertCheck::NotModelled {
                reason: "synthetic measured cutting-point frame".into(),
            };
            validate_tool(&tool).unwrap();
        }

        #[test]
        fn a_different_far_corner_is_refused_even_when_the_reference_corner_matches() {
            let job = groove_job();
            let (index, setting) = job
                .tools
                .iter()
                .enumerate()
                .find(|(_, s)| matches!(s.tool.insert, Insert::Groove { .. }))
                .unwrap();
            let mut other = setting.tool.clone();
            let Insert::Groove { width_mm, depth_mm } = other.insert else {
                unreachable!()
            };
            other.insert = Insert::Groove {
                width_mm: width_mm + 1.,
                depth_mm,
            };
            let (lo, hi) = bounds(&geometry(&setting.tool).holder_body);
            let mut model = checked(box_mesh(lo, hi), insert_model(&other, [0.; 3], 0.));
            if let InsertCheck::Model {
                corner_region_mm, ..
            } = &mut model.insert_check
            {
                *corner_region_mm = 1.;
            }
            let j = with_model(&job, index, model);
            let error = validate_tool(&j.tools[index].tool).unwrap_err();
            assert!(error.contains("whole insert outline"), "{error}");
        }

        #[test]
        fn a_tilted_seat_is_part_of_the_cross_check() {
            for (rake, inclination) in [(-6f64, -6f64), (8., -12.), (-12., 8.), (0., 0.)] {
                // A negative insert on a seat of -6 degrees rake and
                // inclination: the declared body is tilted about its nose, and
                // the model must be the tilted insert, not the flat one.
                let mut job = job();
                {
                    let body = job.tools[0].tool.body.as_mut().unwrap();
                    let insert = body.insert.as_mut().unwrap();
                    insert.insert_clearance_deg = 0.;
                    insert.rake_deg = rake;
                    insert.inclination_deg = inclination;
                }
                let tool = &job.tools[0].tool;
                let (lo, hi) = bounds(&geometry(tool).holder_body);
                let flat = insert_model(tool, [0.; 3], 0.);
                // The seat, written out here independently (ISO 3002-1): the
                // rake about the major edge (5 degrees from +x toward +z in the
                // tool frame, x radial), then the inclination about the
                // in-plane direction across it, both about the nose centre.
                // The checks' frame is (u, v) = (z, x).
                let e = [5f64.to_radians().cos(), 5f64.to_radians().sin()];
                // Across the edge into the insert: toward its centroid (of
                // its area; the mean of the face polygon's vertices is not
                // inside this wedge's side of the nose center, its nose arc
                // having some fifty of them).
                let face = &geometry(tool).insert[0];
                let middle = (0..face.len()).fold([0., 0.], |m, i| {
                    let (p, n) = (face[i], face[(i + 1) % face.len()]);
                    let w = p[0] * n[1] - n[0] * p[1];
                    [m[0] + w * (p[1] + n[1]), m[1] + w * (p[0] + n[0])]
                });
                let area = (0..face.len()).fold(0., |a, i| {
                    let (p, n) = (face[i], face[(i + 1) % face.len()]);
                    a + p[0] * n[1] - n[0] * p[1]
                });
                let middle = [middle[0] / area, middle[1] / area];
                let mut q = [-e[1], e[0]];
                if q[0] * middle[0] + q[1] * middle[1] < 0. {
                    q = [-q[0], -q[1]];
                }
                let lambda = inclination.to_radians();
                let gamma = (rake.to_radians().tan() * lambda.cos()).atan();
                let seat = |p: V3| {
                    let (x, z, y) = (p[1], p[0], p[2]);
                    let (a, b) = (x * e[0] + z * e[1], x * q[0] + z * q[1]);
                    let (b, c) = (
                        b * (-gamma).cos() - y * (-gamma).sin(),
                        b * (-gamma).sin() + y * (-gamma).cos(),
                    );
                    // A negative inclination raises the edge away from the
                    // nose: a rotation by its negative.
                    let (a, c) = (
                        a * lambda.cos() + c * lambda.sin(),
                        -a * lambda.sin() + c * lambda.cos(),
                    );
                    [a * e[1] + b * q[1], a * e[0] + b * q[0], c]
                };
                let tilted: Vec<[V3; 3]> = flat.iter().map(|t| t.map(seat)).collect();
                let with = |insert: Vec<[V3; 3]>| {
                    let j = with_model(&job, 0, checked(box_mesh(lo, hi), insert));
                    validate_tool(&j.tools[0].tool)
                };
                assert_eq!(with(tilted), Ok(()));
                if rake == 0. && inclination == 0. {
                    assert_eq!(with(flat), Ok(()));
                } else {
                    let err = with(flat).unwrap_err();
                    assert!(
                        err.contains("camlib does not fit a model to its insert"),
                        "{err}"
                    );
                }
            }
        }

        #[test]
        fn a_block_on_the_bar_clears_where_its_hull_fouls() {
            // The bar with a coolant block 45 mm behind the nose: the bore
            // is 34 mm deep, so the block stays in front of the face.
            let job = bore_job();
            let tool = &job.tools[1].tool;
            let (lo, hi) = bounds(&geometry(tool).holder_body);
            let bar = [lo[1], hi[1], lo[2], hi[2]];
            let block = [lo[1] - 6., hi[1] + 9., lo[2] - 8., hi[2] + 8.];
            let mut real = box_mesh(lo, hi);
            real.extend(loft(45., block, 60., block));
            let plan_of = |body: Vec<[V3; 3]>| plan(&with_model(&job, 1, model(body, 0., 0.5)));
            let clear = plan_of(real).unwrap();
            let plain = plan(&job).unwrap();
            for (r, s) in clear.reports.iter().zip(&plain.reports) {
                assert!((r.min_holder_clearance_mm - s.min_holder_clearance_mm).abs() < 1e-9);
            }
            // The hull of the bar's tip and the block (a part of the whole
            // body's hull) reaches the bore's wall.
            let mut hull = loft(lo[0], bar, 45., block);
            hull.extend(loft(45., block, 60., block));
            let err = plan_of(hull).err().unwrap();
            assert!(err.contains("the holder would hit"), "{err}");
            // The block within reach of the face is caught as the real body.
            let mut near = box_mesh(lo, hi);
            near.extend(loft(20., block, 35., block));
            let err = plan_of(near).err().unwrap();
            assert!(err.contains("the holder would hit"), "{err}");
        }

        #[test]
        fn a_clamp_ahead_of_the_insert_is_caught_outside() {
            // Roughing a shaft: the holder's box, and a clamp reaching
            // 1.5 mm ahead of the nose 2 mm above it (as `head_ahead`).
            let mut job = job();
            job.stock.z_max_mm = 0.;
            job.stock.z_min_mm = -45.;
            job.operations
                .retain(|o| matches!(o, TurnOperation::Rough { .. }));
            let tool = &job.tools[0].tool;
            let (lo, hi) = bounds(&geometry(tool).holder_body);
            let plan_of = |body: Vec<[V3; 3]>| plan(&with_model(&job, 0, model(body, 0., 0.5)));
            plan_of(box_mesh(lo, hi)).unwrap();
            let mut clamp = box_mesh(lo, hi);
            clamp.extend(box_mesh([-1.5, 2., 0.], [5., 12., 4.]));
            let err = plan_of(clamp).err().unwrap();
            assert!(err.contains("the holder would hit the part"), "{err}");
            // 6 mm above the nose it clears the shoulder.
            let mut high = box_mesh(lo, hi);
            high.extend(box_mesh([-1.5, 6., 0.], [5., 12., 4.]));
            plan_of(high).unwrap();
            // The mesh's error is part of the body: the same holder known
            // only to 0.05 mm is at least that much nearer the stock.
            let clearance = |error: f64| {
                plan(&with_model(&job, 0, model(box_mesh(lo, hi), error, 0.5)))
                    .unwrap()
                    .reports[0]
                    .min_holder_clearance_mm
            };
            let (exact, grown) = (clearance(0.), clearance(0.05));
            assert!(grown <= exact - 0.05 + 1e-9, "{exact} {grown}");
        }

        /// The cost of a dense model (run with --ignored --nocapture).
        #[test]
        #[ignore = "measurement"]
        fn dense_model_cost() {
            let job = bore_job();
            let tool = &job.tools[1].tool;
            let (lo, hi) = bounds(&geometry(tool).holder_body);
            // A round bar in the built-in bar's box, 100 rings along, with a
            // tapered neck (no two slices alike): 512 facets round, and the
            // 72 a tessellation to 0.005 mm gives a bar of this size.
            for around in [512, 72] {
                dense(&job, lo, hi, around);
            }
        }
        fn dense(job: &TurningJob, lo: V3, hi: V3, around: usize) {
            let axis = [(lo[1] + hi[1]) / 2., 0.];
            let r = (hi[1] - lo[1]) / 2.;
            let mut rings: Vec<[f64; 2]> = (0..=40)
                .map(|k| [0.5 + 0.25 * k as f64, r * (0.8 + 0.005 * k as f64)])
                .collect();
            rings.extend((1..=100).map(|k| [10.5 + 0.69 * k as f64, r]));
            let body = revolved(axis, &rings, around, around);
            let triangles = body.len();
            let error = r * (1. - (std::f64::consts::PI / around as f64).cos());
            let model = model(body, error, 0.25);
            let started = std::time::Instant::now();
            let pieces = model.pieces("bar", true).unwrap();
            let reduce = started.elapsed();
            let vertices: usize = pieces.iter().map(Vec::len).sum();
            let modelled = with_model(job, 1, model);
            let run = |j: &TurningJob| {
                let started = std::time::Instant::now();
                let p = plan(j).unwrap();
                (
                    started.elapsed(),
                    p.reports.iter().map(|r| r.moves).sum::<usize>(),
                )
            };
            let started = std::time::Instant::now();
            geometry(&modelled.tools[1].tool);
            let again = started.elapsed();
            // One move's images of the body (as `travel` builds them): each
            // piece at the move's two ends, projected and radial.
            let started = std::time::Instant::now();
            let mut kept = 0;
            for k in 0..20 {
                let ends = [[-10., 9. + 0.01 * k as f64], [-12., 9.5]];
                for radial in [false, true] {
                    for piece in &pieces {
                        let image = piece.iter().flat_map(|p| {
                            ends.iter().map(move |c| {
                                let v = c[1] + p[1];
                                [c[0] + p[0], if radial { v.hypot(p[2]) } else { v }]
                            })
                        });
                        kept += hull(image.collect()).len();
                    }
                }
            }
            let images = started.elapsed() / 20;
            assert!(kept > 0);
            let (plain, moves) = run(job);
            let (dense, same) = run(&modelled);
            assert_eq!(moves, same);
            println!(
                "model ({around} facets round, error {error:.5} mm): {triangles} triangles -> {} pieces, {vertices} vertices in {reduce:?} (the tool's geometry again, from the kept pieces: {again:?}; one move's images of the body: {images:?}); plan of {moves} moves: {plain:?} built-in holder, {dense:?} with the model ({:?} per move more)",
                pieces.len(),
                dense.saturating_sub(plain) / moves as u32
            );
        }
    }

    /// Lathe tool-change modes (#416): where each change leaves the new
    /// tool's controlled point, and that every check starts from there.
    mod tool_change {
        use super::*;

        /// The shaft with its groove: face and rough with the turning tool
        /// (T1), groove and part off with the grooving blade (T2), from the
        /// start at radius 30, z 20. The offsets from the carriage reference:
        /// the turning tool's tip at (-25, -40), the blade's at `blade`.
        fn two_tools(mode: TurnToolChange, blade: [f64; 2]) -> TurningJob {
            let mut j = groove_job();
            j.tool_change = mode;
            j.tools[0].carriage_to_tip_mm = Some([-25., -40.]);
            j.tools[1].carriage_to_tip_mm = Some(blade);
            j
        }
        /// The carriage reference when the turning tool's tip is at the
        /// start: (30, 20) - (-25, -40).
        const CARRIAGE: [f64; 2] = [55., 60.];
        /// A blade 3 mm shorter toward the axis and 12 mm longer toward the
        /// chuck than the turning tool.
        const BLADE: [f64; 2] = [-22., -52.];

        fn changes(plan: &TurnPlan) -> Vec<(String, Vec3)> {
            plan.events
                .iter()
                .filter_map(|e| match e {
                    Event::ToolChange {
                        tool,
                        position_after_mm,
                        ..
                    } => Some((tool.clone(), *position_after_mm)),
                    _ => None,
                })
                .collect()
        }
        fn motions(plan: &TurnPlan) -> Vec<&Motion> {
            plan.events
                .iter()
                .filter_map(|e| match e {
                    Event::Motion { motion } => Some(motion),
                    _ => None,
                })
                .collect()
        }
        /// The first move of `tool` and the move before it.
        fn around_change<'a>(plan: &'a TurnPlan, tool: &str) -> (&'a Motion, &'a Motion) {
            let all = motions(plan);
            let first = all.iter().position(|m| m.tool == tool).unwrap();
            (all[first - 1], all[first])
        }
        type Vec3 = [f64; 3];

        #[test]
        fn the_tip_kept_is_the_default_and_reads_no_offset() {
            let plain = groove_job();
            assert_eq!(plain.tool_change, TurnToolChange::TipKept);
            // Declared offsets change nothing: every tool starts at the start.
            let declared = two_tools(TurnToolChange::TipKept, BLADE);
            let (a, b) = (plan(&plain).unwrap(), plan(&declared).unwrap());
            assert_eq!(
                serde_json::to_string(&a.events).unwrap(),
                serde_json::to_string(&b.events).unwrap()
            );
            assert_eq!(
                changes(&a),
                vec![
                    ("cnmg".to_string(), [30., 0., 20.]),
                    ("groove3".to_string(), [30., 0., 20.])
                ]
            );
            let (before, first) = around_change(&a, "groove3");
            assert_eq!(before.curve.end(), [30., 0., 20.]);
            assert_eq!(first.curve.start(), [30., 0., 20.]);
            // The default is not written: a setup without a mode reads and
            // writes as it did before the mode existed.
            let text = serde_json::to_string(&plain).unwrap();
            assert!(!text.contains("tool_change") && !text.contains("carriage_to_tip_mm"));
            let read: TurningJob = serde_json::from_str(&text).unwrap();
            assert_eq!(read.tool_change, TurnToolChange::TipKept);
            let manifest = lathe_manifest(&plain);
            assert!(
                !String::from_utf8(manifest.canonical_bytes().unwrap())
                    .unwrap()
                    .contains("tool_change")
            );
        }

        #[test]
        fn the_carriage_kept_moves_the_tip_by_the_offset_difference() {
            let j = two_tools(TurnToolChange::CarriageKept, BLADE);
            let plan = plan(&j).unwrap();
            // The first tool starts at the declared start. The turning tool
            // is put away with its tip at (30, 20): the carriage is at
            // (55, 60), and stays; the blade's tip is at (55, 60) + (-22, -52).
            assert_eq!(
                changes(&plan),
                vec![
                    ("cnmg".to_string(), [30., 0., 20.]),
                    ("groove3".to_string(), [33., 0., 8.])
                ]
            );
            let (before, first) = around_change(&plan, "groove3");
            assert_eq!(before.curve.end(), [30., 0., 20.]);
            assert_eq!(
                [CARRIAGE[0] + BLADE[0], 0., CARRIAGE[1] + BLADE[1]],
                [33., 0., 8.]
            );
            assert_eq!(first.curve.start(), [33., 0., 8.]);
            assert_eq!(first.kind, MoveKind::Rapid);
            // The same cuts as with the tip kept: only the way in differs.
            let kept = super::plan(&two_tools(TurnToolChange::TipKept, BLADE)).unwrap();
            assert_eq!(plan.stock.cells(), kept.stock.cells());
            assert_ne!(
                around_change(&kept, "groove3").1.curve.start(),
                first.curve.start()
            );
        }

        #[test]
        fn a_machine_position_places_each_tool_by_its_own_offset() {
            let mode = TurnToolChange::MachinePosition {
                position_mm: CARRIAGE,
            };
            let j = two_tools(mode, BLADE);
            let plan = plan(&j).unwrap();
            assert_eq!(
                changes(&plan),
                vec![
                    ("cnmg".to_string(), [30., 0., 20.]),
                    ("groove3".to_string(), [33., 0., 8.])
                ]
            );
            // Each tool is put away at its own change position (the
            // carriage at the stated position), so the change moves nothing
            // that was not checked; the run ends there too.
            let (before, first) = around_change(&plan, "groove3");
            assert_eq!(before.curve.end(), [30., 0., 20.]);
            assert_eq!(first.curve.start(), [33., 0., 8.]);
            let end = motions(&plan).last().unwrap().curve.end();
            assert!(
                (end[0] - 33.).abs() < 1e-12 && (end[2] - 8.).abs() < 1e-12,
                "{end:?}"
            );
            // The setup starts where the first change leaves the first tool.
            let mut away = j.clone();
            away.initial_position_mm = [31., 20.];
            let error = super::plan(&away).err().unwrap();
            assert!(
                error.contains("initial_position_mm")
                    && error.contains("\"cnmg\"")
                    && error.contains("radius 30, z 20"),
                "{error}"
            );
        }

        #[test]
        fn a_first_move_from_the_true_tip_into_the_stock_or_the_chuck_is_found() {
            // A blade 18 mm longer toward the axis and 50 mm toward the
            // chuck: with the carriage kept its tip is at (55, 60) +
            // (-43, -90) = (12, -30), inside the part (radius 15 there).
            // Judged as if the tip were kept, the same program starts the
            // blade at (30, 20) and every move is clear.
            let deep = [-43., -90.];
            let assumed = two_tools(TurnToolChange::TipKept, deep);
            let assumed_plan = plan(&assumed).expect("clear from the assumed start");
            for mode in [
                TurnToolChange::CarriageKept,
                TurnToolChange::MachinePosition {
                    position_mm: CARRIAGE,
                },
            ] {
                let error = plan(&two_tools(mode, deep)).err().unwrap();
                assert!(
                    error.starts_with("groove:")
                        && error.contains("into the part")
                        && error.contains("tool change leaves tool \"groove3\" before it moves")
                        && error.contains("radius 12, z -30"),
                    "{mode:?}: {error}"
                );
            }
            // The posted program read back: its first block after the T word
            // ends where the plan's did. From the assumed start it is clear;
            // from the true tip the same block crosses the bar.
            let block = around_change(&assumed_plan, "groove3").1.clone();
            let before = |j: &TurningJob| {
                let mut replay = TurnReplay::new(j.clone()).unwrap();
                for m in motions(&assumed_plan) {
                    if m.id == block.id {
                        break;
                    }
                    replay.motion(m).unwrap();
                }
                replay
            };
            before(&assumed).motion(&block).expect("clear as assumed");
            let mut real = block.clone();
            real.curve = Curve::Line {
                start: [12., 0., -30.],
                end: block.curve.end(),
            };
            let error = before(&assumed).motion(&real).err().unwrap();
            assert!(error.contains("into the part"), "{error}");

            // A blade whose tip is left at radius 15.25, z -30: outside the
            // part (15) but in the roughing allowance the bar still has
            // there (15.3). A tool standing in the stock is found too.
            let shallow = [-39.75, -90.];
            plan(&two_tools(TurnToolChange::TipKept, shallow))
                .expect("clear from the assumed start");
            let error = plan(&two_tools(TurnToolChange::CarriageKept, shallow))
                .err()
                .unwrap();
            assert!(
                error.starts_with("groove:")
                    && error.contains("touch the stock")
                    && error.contains("radius 15.25, z -30"),
                "{error}"
            );

            // A blade 112 mm long toward the chuck: its tip at (30, -52),
            // outside the bar but behind the chuck face (z -50).
            let long = [-25., -112.];
            plan(&two_tools(TurnToolChange::TipKept, long)).expect("clear from the assumed start");
            let error = plan(&two_tools(TurnToolChange::CarriageKept, long))
                .err()
                .unwrap();
            assert!(
                error.starts_with("groove:")
                    && error.contains("reach the chuck")
                    && error.contains("radius 30, z -52"),
                "{error}"
            );
        }

        #[test]
        fn a_missing_offset_is_refused_by_name() {
            for mode in [
                TurnToolChange::CarriageKept,
                TurnToolChange::MachinePosition {
                    position_mm: CARRIAGE,
                },
            ] {
                let mut j = two_tools(mode, BLADE);
                j.tools[1].carriage_to_tip_mm = None;
                let error = plan(&j).err().unwrap();
                assert!(
                    error.contains("tool \"groove3\" has no carriage_to_tip_mm")
                        && error.contains("camlib assumes none"),
                    "{error}"
                );
                // Before any move, and in the stream's manifest too.
                let never = std::sync::atomic::AtomicBool::new(false);
                assert!(TurnSession::new(&j, &never).is_err());
                let mut manifest = lathe_manifest(&two_tools(mode, BLADE));
                manifest.turning.as_mut().unwrap().tools[1].carriage_to_tip_mm = None;
                assert!(
                    manifest
                        .validate()
                        .err()
                        .unwrap()
                        .contains("tool \"groove3\" has no carriage_to_tip_mm")
                );
                let mut j = two_tools(mode, BLADE);
                j.tools[0].carriage_to_tip_mm = Some([f64::NAN, 0.]);
                assert!(plan(&j).err().unwrap().contains("tool \"cnmg\""));
                // A tool no operation uses needs none.
                let mut j = two_tools(mode, BLADE);
                j.tools.push(TurnToolSetting {
                    tool: TurningTool {
                        id: "spare".into(),
                        ..j.tools[0].tool.clone()
                    },
                    number: 3,
                    offset: 3,
                    carriage_to_tip_mm: None,
                });
                plan(&j).unwrap();
            }
            let bad = TurnToolChange::MachinePosition {
                position_mm: [f64::INFINITY, 0.],
            };
            assert!(
                plan(&two_tools(bad, BLADE))
                    .err()
                    .unwrap()
                    .contains("position_mm")
            );
        }

        #[test]
        fn the_stream_and_the_replay_start_each_tool_from_the_same_tip() {
            use crate::stream::{DEFAULT_FRAME_LIMIT, StreamProducer, StreamReceiver};
            let kind = |f: &[u8]| u16::from_le_bytes([f[10], f[11]]);
            for (mode, tip) in [
                (TurnToolChange::TipKept, [30., 0., 20.]),
                (TurnToolChange::CarriageKept, [33., 0., 8.]),
                (
                    TurnToolChange::MachinePosition {
                        position_mm: CARRIAGE,
                    },
                    [33., 0., 8.],
                ),
            ] {
                let j = two_tools(mode, BLADE);
                let manifest = lathe_manifest(&j);
                assert_eq!(
                    manifest
                        .tool_change_tip("groove3", [30., 0., 20.], Some("cnmg"))
                        .unwrap(),
                    Some(tip),
                    "{mode:?}"
                );
                let never = std::sync::atomic::AtomicBool::new(false);
                let mut producer = StreamProducer::new(manifest.clone()).unwrap();
                let mut frames = vec![];
                crate::regeneration::run_turning(&mut producer, &never, |f| {
                    frames.push(f.to_vec());
                    Ok(())
                })
                .unwrap();
                // An independent receiver accepts the blade's first move
                // only from where the mode leaves it.
                let mut receiver = StreamReceiver::new(manifest.clone()).unwrap();
                let mut starts = vec![];
                for f in &frames {
                    match kind(f) {
                        10 => {
                            let last = receiver.last_tool().map(str::to_string);
                            let motion = receiver.accept(f, DEFAULT_FRAME_LIMIT).unwrap();
                            if last.as_deref() == Some("cnmg") && motion.tool == "groove3" {
                                starts.push(motion.curve.start());
                            }
                        }
                        4 => receiver.accept_end(f, DEFAULT_FRAME_LIMIT).unwrap(),
                        _ => {}
                    }
                }
                assert!(receiver.is_finished());
                assert_eq!(starts, vec![tip], "{mode:?}");
                // The planned moves replay as a posted program's would.
                let plan = plan(&j).unwrap();
                let mut replay = TurnReplay::new(j.clone()).unwrap();
                for m in motions(&plan) {
                    replay.motion(m).unwrap();
                }
                // A producer given the moves (the machine check's replay of
                // a decoded program) places each tool once, at its change.
                let mut given = StreamProducer::new(manifest.clone()).unwrap();
                let mut mounted = None;
                for m in motions(&plan) {
                    if mounted != Some(m.tool.as_str()) {
                        let placed = given.change_tool(&m.tool).unwrap();
                        assert_eq!(placed, m.curve.start(), "{mode:?} {}", m.tool);
                        mounted = Some(m.tool.as_str());
                    }
                    given
                        .push_turn_replayed(m.clone(), DEFAULT_FRAME_LIMIT, &never)
                        .unwrap();
                }
            }
            // A receiver of the carriage-kept run refuses the blade's first
            // move from the tip-kept start.
            let j = two_tools(TurnToolChange::CarriageKept, BLADE);
            let manifest = lathe_manifest(&j);
            let mut frames = vec![];
            let never = std::sync::atomic::AtomicBool::new(false);
            let mut producer = StreamProducer::new(manifest.clone()).unwrap();
            let plan = plan(&j).unwrap();
            let mut session = TurnSession::new(&j, &never).unwrap();
            for (i, op) in j.operations.iter().enumerate() {
                session
                    .operation(op, j.operations.get(i + 1).map(|o| o.tool()))
                    .unwrap();
            }
            let mut deltas = session.take_deltas().into_iter();
            let first = around_change(&plan, "groove3").1.id;
            let mut refused = false;
            for m in motions(&plan) {
                let delta = deltas.next().unwrap();
                let mut motion = m.clone();
                if m.id == first {
                    motion.curve = Curve::Line {
                        start: [30., 0., 20.],
                        end: m.curve.end(),
                    };
                    let error = producer
                        .push_turn_motion(motion, delta, DEFAULT_FRAME_LIMIT, &never)
                        .err()
                        .unwrap();
                    assert!(error.contains("continuity"), "{error}");
                    refused = true;
                    break;
                }
                frames.push(
                    producer
                        .push_turn_motion(motion, delta, DEFAULT_FRAME_LIMIT, &never)
                        .unwrap(),
                );
            }
            assert!(refused && !frames.is_empty());
        }

        /// The carriage kept within a stated bound (#421): no offsets, the
        /// start far enough out for a bound of 30 mm on the radius and 40 mm
        /// along z (the box then spans radius 30..90, z 40..120).
        fn within(bound: [f64; 2]) -> TurningJob {
            let mut j = groove_job();
            j.tool_change = TurnToolChange::CarriageKeptWithin {
                tip_within_mm: bound,
            };
            j.initial_position_mm = [60., 80.];
            j
        }

        #[test]
        fn a_stated_bound_regroups_every_new_tool_at_the_start() {
            let j = within([30., 40.]);
            // No tool declares an offset: none is read.
            assert!(j.tools.iter().all(|t| t.carriage_to_tip_mm.is_none()));
            let plan = plan(&j).unwrap();
            assert_eq!(
                changes(&plan),
                vec![
                    ("cnmg".to_string(), [60., 0., 80.]),
                    ("groove3".to_string(), [60., 0., 80.])
                ]
            );
            let (before, first) = around_change(&plan, "groove3");
            assert_eq!(before.curve.end(), [60., 0., 80.]);
            assert_eq!(first.curve.start(), [60., 0., 80.]);
            // From the start position on, everything is as with the tip
            // kept: the same events, move for move, and the same stock.
            let mut kept = j.clone();
            kept.tool_change = TurnToolChange::TipKept;
            let kept = super::plan(&kept).unwrap();
            assert_eq!(
                serde_json::to_string(&plan.events).unwrap(),
                serde_json::to_string(&kept.events).unwrap()
            );
            assert_eq!(plan.stock.cells(), kept.stock.cells());
            // The mode and its bound are part of the setup and its manifest.
            let text = serde_json::to_string(&j).unwrap();
            assert!(
                text.contains(
                    r#""tool_change":{"mode":"carriage_kept_within","tip_within_mm":[30.0,40.0]}"#
                ),
                "{text}"
            );
            let read: TurningJob = serde_json::from_str(&text).unwrap();
            assert_eq!(read.tool_change, j.tool_change);
            // The exact form is written as it was.
            let exact =
                serde_json::to_string(&two_tools(TurnToolChange::CarriageKept, BLADE)).unwrap();
            assert!(
                exact.contains(r#""tool_change":{"mode":"carriage_kept"}"#),
                "{exact}"
            );
            // An independent receiver accepts the run, and the planned moves
            // replay as a posted program's would (the replay checks each
            // change over its box again).
            use crate::stream::{DEFAULT_FRAME_LIMIT, StreamProducer, StreamReceiver};
            let manifest = lathe_manifest(&j);
            manifest.validate().unwrap();
            let never = std::sync::atomic::AtomicBool::new(false);
            let mut producer = StreamProducer::new(manifest.clone()).unwrap();
            let mut frames = vec![];
            crate::regeneration::run_turning(&mut producer, &never, |f| {
                frames.push(f.to_vec());
                Ok(())
            })
            .unwrap();
            let mut receiver = StreamReceiver::new(manifest).unwrap();
            for f in &frames {
                match u16::from_le_bytes([f[10], f[11]]) {
                    10 => {
                        receiver.accept(f, DEFAULT_FRAME_LIMIT).unwrap();
                    }
                    4 => receiver.accept_end(f, DEFAULT_FRAME_LIMIT).unwrap(),
                    _ => {}
                }
            }
            assert!(receiver.is_finished());
            let mut replay = TurnReplay::new(j.clone()).unwrap();
            for m in motions(&plan) {
                replay.motion(m).unwrap();
            }
        }

        #[test]
        fn a_start_too_close_for_the_bound_is_refused_by_name() {
            // From the shaft's usual start (radius 30, z 20) the box of a
            // 30 x 40 mm bound spans radius 0..60, z -20..60: the bar is in
            // it. With the tip kept the same job plans.
            let mut j = within([30., 40.]);
            j.initial_position_mm = [30., 20.];
            let mut kept = j.clone();
            kept.tool_change = TurnToolChange::TipKept;
            super::plan(&kept).expect("clear when every tool starts at the start");
            let error = plan(&j).err().unwrap();
            for part in [
                "groove: the tool change from \"cnmg\" to \"groove3\" is not clear",
                "within radius ±30 mm, z ±40 mm (tip_within_mm)",
                "where the tool before it stopped (radius 30, z 20)",
                "to the start position (radius 30, z 20)",
                "Start further from the work (the setup's initial_position_mm), or state a smaller tip_within_mm",
            ] {
                assert!(error.contains(part), "{part}: {error}");
            }
            // The refusal comes before any move of the new tool, and before
            // any program: no plan is returned at all.
            // A smaller bound that is true of the tool post fixes it too.
            j.tool_change = TurnToolChange::CarriageKeptWithin {
                tip_within_mm: [5., 10.],
            };
            plan(&j).expect("radius 25..35, z 10..30 is clear of the bar");
        }

        #[test]
        fn the_chuck_and_its_jaws_inside_the_box_are_found() {
            // The start at radius 60, z 30 with a bound of 85 mm along z: the
            // box reaches z -55, behind the chuck face (z -50). The radius
            // stays 30..90, clear of the bar (radius 20).
            let mut j = within([30., 85.]);
            j.initial_position_mm = [60., 30.];
            let mut near = j.clone();
            near.tool_change = TurnToolChange::CarriageKeptWithin {
                tip_within_mm: [30., 20.],
            };
            plan(&near).expect("z 10..50 is in front of everything");
            let error = plan(&j).err().unwrap();
            assert!(
                error.contains("the tool change from \"cnmg\" to \"groove3\" is not clear: the tool would reach the chuck (z below -50.000)")
                    && error.contains("z ±85 mm")
                    && error.contains("start position (radius 60, z 30)"),
                "{error}"
            );
            // With a grip (#418) the jaws hold the bar behind a chuck face
            // further forward: the same start and a bound that cleared the
            // bare chuck now reach them, and the refusal says so.
            let mut held = within([30., 76.]);
            held.initial_position_mm = [60., 30.];
            plan(&held).expect("z -46..106 is in front of the chuck face at z -50");
            held.chuck_z_mm = -44.;
            held.grip = Some(ChuckGrip {
                length_mm: 16.,
                radius_mm: 20.,
            });
            held.operations.truncate(3); // face, rough, groove (no part-off at the jaws)
            let mut bare = held.clone();
            bare.tool_change = TurnToolChange::TipKept;
            super::plan(&bare).expect("the grip itself is in order");
            let error = plan(&held).err().unwrap();
            assert!(
                error.contains("is not clear: the tool would reach the chuck (z below -44.000): its jaws hold the work over the 16 mm behind that face")
                    && error.contains("tip_within_mm"),
                "{error}"
            );
        }

        /// The verdict of one tool change of `job` (a `CarriageKeptWithin`
        /// setup) on `stock`: "cnmg" stopped with its point at `old`,
        /// "groove3" regroups to `to`. Through the replay of a posted
        /// program, with moves of no length (which check nothing
        /// themselves).
        fn change(
            job: &TurningJob,
            stock: &TurnStock,
            old: [f64; 2],
            bound: [f64; 2],
            to: [f64; 2],
        ) -> Result<(), String> {
            let mut j = job.clone();
            j.tool_change = TurnToolChange::CarriageKeptWithin {
                tip_within_mm: bound,
            };
            let mut replay = TurnReplay::new(j)
                .unwrap()
                .with_stock(stock.clone())
                .unwrap();
            let stay = |id, tool: &str, at: [f64; 2]| Motion {
                id,
                operation: "groove".into(),
                tool: tool.into(),
                curve: Curve::Line {
                    start: [at[0], 0., at[1]],
                    end: [at[0], 0., at[1]],
                },
                kind: MoveKind::Rapid,
                feed_mm_min: None,
            };
            replay.motion(&stay(1, "cnmg", old)).unwrap();
            replay.motion(&stay(2, "groove3", to)).map(|_| ())
        }
        /// The blade standing with its point at `at` (a box of no size).
        fn stands(job: &TurningJob, stock: &TurnStock, at: [f64; 2]) -> Result<(), String> {
            change(job, stock, at, [0., 0.], at)
        }
        /// The shaft with its groove cut (radius 12 over z -28..-25, the
        /// roughed shoulders at 15.3 either side) and where the 2 mm blade's
        /// point is, along z, when the blade is in the middle of the 3 mm
        /// groove.
        fn grooved() -> (TurningJob, TurnStock, f64) {
            let mut j = groove_job();
            j.operations.truncate(3); // face, rough, groove
            let plan = plan(&j).unwrap();
            // The groove's two plunges end at its bottom, 1 mm apart.
            let mut bottoms: Vec<f64> = motions(&plan)
                .iter()
                .filter(|m| m.operation == "groove" && m.kind != MoveKind::Rapid)
                .map(|m| m.curve.end())
                .filter(|end| (end[0] - 12.).abs() < 1e-9)
                .map(|end| end[2])
                .collect();
            bottoms.sort_by(f64::total_cmp);
            bottoms.dedup();
            let (lo, hi) = (bottoms[0], *bottoms.last().unwrap());
            assert!((hi - lo - 1.).abs() < 1e-9, "{bottoms:?}");
            (j, plan.stock, (lo + hi) / 2.)
        }

        #[test]
        fn a_collision_met_only_from_inside_the_box_is_refused() {
            // A box whose four corners and whose centre are all clear, with
            // material reaching into it across its lower edge. The lower
            // left corner is the blade standing in the groove (0.5 mm from
            // either wall, 1.5 mm above its bottom); from there the lower
            // edge runs toward the face at radius 13.5, through the shoulder
            // beside the groove (radius 15.3 over z -25..-20) and the shaft's
            // step, and comes out in front of the face.
            let (j, stock, z) = grooved();
            let (lo, hi) = ([13.5, z], [40., 12.]);
            let corners = [lo, [hi[0], lo[1]], hi, [lo[0], hi[1]]];
            let centre = [(lo[0] + hi[0]) / 2., (lo[1] + hi[1]) / 2.];
            for at in corners.iter().chain([&centre]) {
                stands(&j, &stock, *at).unwrap_or_else(|e| panic!("{at:?}: {e}"));
            }
            // On the lower edge, between its corners: in the shoulder.
            let edge = [13.5, -23.];
            let error = stands(&j, &stock, edge).err().unwrap();
            assert!(error.contains("is not clear"), "{error}");
            // Inside the box, on no edge: in the shoulder too.
            let inside = [14.5, -22.];
            assert!(
                lo[0] < inside[0] && inside[0] < hi[0] && lo[1] < inside[1] && inside[1] < hi[1]
            );
            stands(&j, &stock, inside).unwrap_err();
            // The box is refused: checking its corners (or its corners and
            // centre) would have released it.
            let bound = [(hi[0] - lo[0]) / 2., (hi[1] - lo[1]) / 2.];
            assert_eq!(regroup_region(centre, bound, centre), corners);
            let error = change(&j, &stock, centre, bound, centre).err().unwrap();
            assert!(
                error.contains("the tool change from \"cnmg\" to \"groove3\" is not clear")
                    && error.contains("tip_within_mm"),
                "{error}"
            );
            // Without the shoulder in it the same kind of box is clear: one
            // that stays in front of the face.
            change(&j, &stock, [26.75, 20.], [13.25, 8.], [26.75, 20.]).unwrap();
        }

        #[test]
        fn a_released_box_is_clear_at_every_point_and_on_every_way_to_the_start() {
            // Boxes about the grooved shaft, many of them reaching into the
            // groove, the shoulders, the face or the bar. Whenever the box
            // check releases a change, the blade standing at every sampled
            // point of the box is clear (corners, edges and interior), and
            // so is every point of the rectangle between such a point and
            // the regroup's target: whatever the two axes' rates, the rapid
            // stays in it. A box may be refused though its samples are
            // clear (the hull of a tool part over the box is a bound), never
            // the other way round.
            let (j, stock, groove_z) = grooved();
            let mut seed = 0x2545_f491_4f6c_dd1d_u64;
            let mut next = move |lo: f64, hi: f64| {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                lo + (hi - lo) * ((seed >> 11) as f64 / (1u64 << 53) as f64)
            };
            let (mut released, mut refused, mut corners_alone_would_pass) = (0, 0, 0);
            for case in 0..60 {
                // Every third box has its lower left corner in the groove.
                let lo = if case % 3 == 0 {
                    [next(12.6, 14.8), groove_z + next(-0.3, 0.3)]
                } else {
                    [next(8., 30.), next(-45., 10.)]
                };
                let size = [next(0.5, 30.), next(0.5, 40.)];
                let hi = [lo[0] + size[0], lo[1] + size[1]];
                let old = [(lo[0] + hi[0]) / 2., (lo[1] + hi[1]) / 2.];
                let bound = [size[0] / 2., size[1] / 2.];
                // The regroup's target: the box's centre, or a point beyond
                // the box (the region then grows to hold it).
                let to = if case % 4 == 0 {
                    [hi[0] + next(0., 10.), hi[1] + next(0., 10.)]
                } else {
                    old
                };
                let region = regroup_region(old, bound, to);
                let (lo, hi) = (region[0], region[2]);
                let at =
                    |fr: f64, fz: f64| [lo[0] + fr * (hi[0] - lo[0]), lo[1] + fz * (hi[1] - lo[1])];
                let samples: Vec<[f64; 2]> = (0..=6)
                    .flat_map(|a| (0..=6).map(move |b| (a as f64 / 6., b as f64 / 6.)))
                    .map(|(a, b)| at(a, b))
                    .collect();
                match change(&j, &stock, old, bound, to) {
                    Ok(()) => {
                        released += 1;
                        for p in &samples {
                            stands(&j, &stock, *p).unwrap_or_else(|e| {
                                panic!(
                                    "case {case}: released box {lo:?}..{hi:?}, but at {p:?}: {e}"
                                )
                            });
                        }
                    }
                    Err(error) => {
                        assert!(error.contains("is not clear"), "{error}");
                        refused += 1;
                        let clear = |p: [f64; 2]| stands(&j, &stock, p).is_ok();
                        if region.iter().all(|c| clear(*c)) {
                            corners_alone_would_pass += 1;
                        }
                    }
                }
            }
            assert!(released >= 5 && refused >= 5, "{released} {refused}");
            assert!(corners_alone_would_pass >= 3, "{corners_alone_would_pass}");
        }

        #[test]
        fn the_region_holds_the_box_and_the_way_to_a_target_outside_it() {
            // The target in the box: the box itself.
            assert_eq!(
                regroup_region([30., 20.], [5., 10.], [30., 20.]),
                [[25., 10.], [35., 10.], [35., 30.], [25., 30.]]
            );
            // A target outside it: the rectangle about both. From the
            // corner (25, 10) a rapid to (50, 40) that runs z first passes
            // (25, 40), which is in the region and not in the hull of the
            // box and the target.
            let region = regroup_region([30., 20.], [5., 10.], [50., 40.]);
            assert_eq!(region, [[25., 10.], [50., 10.], [50., 40.], [25., 40.]]);
            // The replay of a program whose old tool stopped away from where
            // the new one starts checks that whole rectangle: here it
            // reaches from in front of the face down beside the shoulder.
            let (j, stock, _) = grooved();
            stands(&j, &stock, [30., 20.]).unwrap();
            stands(&j, &stock, [14., -23.]).unwrap_err();
            change(&j, &stock, [30., 20.], [1., 1.], [30., 20.]).unwrap();
            let error = change(&j, &stock, [14., 20.], [1., 1.], [30., -23.])
                .err()
                .unwrap();
            assert!(error.contains("is not clear"), "{error}");
        }

        #[test]
        fn the_read_back_program_is_held_to_the_same_box() {
            // Planned and released with a bound of 30 x 40 mm from a start
            // far out. The same moves read back for a tool post with a
            // larger bound (60 x 90: radius 0..120, z -10..170 holds the
            // bar's front) are refused at the blade's change, by the replay
            // alone: no planner is asked.
            let j = within([30., 40.]);
            let plan = plan(&j).unwrap();
            let first = around_change(&plan, "groove3").1.id;
            let mut wide = j.clone();
            wide.tool_change = TurnToolChange::CarriageKeptWithin {
                tip_within_mm: [60., 90.],
            };
            let mut replay = TurnReplay::new(wide).unwrap();
            let mut refused = None;
            for m in motions(&plan) {
                match replay.motion(m) {
                    Ok(_) => assert!(m.id < first, "the change was let through"),
                    Err(error) => {
                        refused = Some((m.id, error));
                        break;
                    }
                }
            }
            let (id, error) = refused.expect("the change is refused");
            assert_eq!(id, first);
            assert!(
                error.contains("the tool change from \"cnmg\" to \"groove3\" is not clear")
                    && error.contains("within radius ±60 mm, z ±90 mm"),
                "{error}"
            );
            // It says the program read back was checked, and from where
            // (#424): the old tool's last point and the regroup's target.
            let start = j.initial_position_mm;
            assert!(
                error.ends_with(&format!(
                    "({REGROUP_READ_BACK}: the tool before it stopped at radius {}, z {} and the regroup rapid goes to radius {}, z {}, as written)",
                    start[0], start[1], start[0], start[1]
                )),
                "{error}"
            );
            // The first tool has no tool before it: nothing to regroup, as
            // in the plan.
            assert_eq!(motions(&plan)[0].tool, "cnmg");
        }

        #[test]
        fn a_bound_is_stated_whole_and_never_contradicted() {
            for bad in [[-1., 40.], [30., f64::NAN], [f64::INFINITY, 1.]] {
                let error = plan(&within(bad)).err().unwrap();
                assert!(
                    error.contains("tip_within_mm must be two finite distances"),
                    "{error}"
                );
                let mut manifest = lathe_manifest(&within([30., 40.]));
                manifest.turning.as_mut().unwrap().tool_change =
                    TurnToolChange::CarriageKeptWithin { tip_within_mm: bad };
                assert!(manifest.validate().is_err());
            }
            // A mode without its bound does not read: nothing is defaulted.
            let text = serde_json::to_string(&within([30., 40.])).unwrap();
            let bare = text.replace(r#","tip_within_mm":[30.0,40.0]"#, "");
            assert_ne!(bare, text);
            assert!(serde_json::from_str::<TurningJob>(&bare).is_err());
            // Nor is a bound on the exact form dropped and the rest read.
            let exact = text.replace("carriage_kept_within", "carriage_kept");
            assert!(serde_json::from_str::<TurningJob>(&exact).is_err());
            // The forms that existed read as they did.
            for (wire, mode) in [
                (r#"{"mode":"tip_kept"}"#, TurnToolChange::TipKept),
                (r#"{"mode":"carriage_kept"}"#, TurnToolChange::CarriageKept),
                (
                    r#"{"mode":"machine_position","position_mm":[55.0,60.0]}"#,
                    TurnToolChange::MachinePosition {
                        position_mm: CARRIAGE,
                    },
                ),
            ] {
                assert_eq!(serde_json::from_str::<TurnToolChange>(wire).unwrap(), mode);
                assert_eq!(serde_json::to_string(&mode).unwrap(), wire);
            }
            for wire in [
                r#"{"mode":"machine_position"}"#,
                r#"{"mode":"turret"}"#,
                r#"{"mode":"tip_kept","position_mm":[55.0,60.0]}"#,
                r#"{"mode":"carriage_kept","offset":1}"#,
            ] {
                assert!(
                    serde_json::from_str::<TurnToolChange>(wire).is_err(),
                    "{wire}"
                );
            }
            // Offsets may still be declared; none is read, but two that are
            // further apart than the bound say the bound is false.
            let mut j = within([30., 40.]);
            j.tools[0].carriage_to_tip_mm = Some([-25., -40.]);
            j.tools[1].carriage_to_tip_mm = Some(BLADE); // 3 and 12 mm apart
            let with = plan(&j).unwrap();
            assert_eq!(
                serde_json::to_string(&with.events).unwrap(),
                serde_json::to_string(&plan(&within([30., 40.])).unwrap().events).unwrap()
            );
            j.tool_change = TurnToolChange::CarriageKeptWithin {
                tip_within_mm: [30., 10.],
            };
            let error = plan(&j).err().unwrap();
            assert!(
                error.contains("tools \"cnmg\" and \"groove3\"")
                    && error.contains("radius 3, z 12 mm apart")
                    && error.contains("the bound does not hold for these tools"),
                "{error}"
            );
        }

        #[test]
        fn a_start_the_nose_offset_does_not_round_trip_still_starts_exactly() {
            // (32 + 0.8) - 0.8 is not 32 in binary floating point (the 0.8 mm
            // nose's tip offset): the program's point is carried from move
            // to move, not recomputed from the nose center, so the first
            // move starts at the stated position itself (a receiver of the
            // moves refuses anything else as a jump).
            assert_ne!((32.0_f64 + 0.8) - 0.8, 32.);
            let mut j = job();
            j.initial_position_mm = [32., 20.];
            let plan = plan(&j).unwrap();
            let first = motions(&plan)[0];
            assert_eq!(first.curve.start(), [32., 0., 20.]);
            // A move along Z keeps its X exactly (a post that writes one axis
            // per rapid refuses a move of both).
            assert_eq!(first.curve.end()[0], 32.);
            assert_ne!(first.curve.end()[2], 20.);
            // Every move starts exactly where the one before it ended.
            for pair in motions(&plan).windows(2) {
                assert_eq!(pair[0].curve.end(), pair[1].curve.start());
            }
            let manifest = lathe_manifest(&j);
            let never = std::sync::atomic::AtomicBool::new(false);
            let mut producer = crate::stream::StreamProducer::new(manifest).unwrap();
            crate::regeneration::run_turning(&mut producer, &never, |_| Ok(())).unwrap();
        }
    }
}
