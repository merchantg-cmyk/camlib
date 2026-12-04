//! The default formatter: a port of the Python `GCodePost` (and the
//! `PostProcessor` helpers it uses), hook for hook, so that both write the
//! same blocks for the same events. Nothing here is trusted: the engine
//! decodes every block with the independent decoder (`super::decode`) and
//! the native intent checker compares the result with the planned events.
use super::controller::Controller;
use super::machine::{Machine, ToolSetting};
use crate::motion::{
    CompensationSide, Coolant, Curve, DrillCycle, Event, Motion, MoveKind, SpindleDirection, Vec3,
};
use crate::probe::{Leg, ProbeCycle, ProbeFeature, ProbeResult};
use std::collections::BTreeMap;

/// What a hook is called with.
pub enum Hook<'a> {
    /// `on_begin`: the program header (its geometry tolerance).
    Begin {
        tolerance_mm: f64,
    },
    Event(&'a Event),
    Finish,
}

/// The Python hook a `Hook` calls.
fn hook_name(hook: &Hook<'_>) -> &'static str {
    match hook {
        Hook::Begin { .. } => "on_begin",
        Hook::Finish => "on_finish",
        Hook::Event(e) => match e {
            Event::Motion { .. } => "on_motion",
            Event::ToolChange { .. } => "on_tool_change",
            Event::Spindle { .. } => "on_spindle",
            Event::Coolant { .. } => "on_coolant",
            Event::WorkOffset { .. } => "on_work_offset",
            Event::Stop { .. } => "on_stop",
            Event::Dwell { .. } => "on_dwell",
            Event::Cycle { .. } => "on_cycle",
            Event::SpindleOrient { .. } => "on_spindle_orient",
            Event::Beam { .. } => "on_beam",
            Event::BeamMark { .. } => "on_beam_mark",
            Event::BeamStart { .. } => "on_beam_start",
            Event::HeightControl { .. } => "on_height_control",
            Event::SurfaceSpeed { .. } => "on_surface_speed",
            Event::FeedPerRev { .. } => "on_feed_per_rev",
            Event::CutterCompensation { .. } => "on_cutter_compensation",
            Event::Probe { .. } => "on_probe",
        },
    }
}

#[derive(Clone)]
pub struct DefaultPost {
    machine: Machine,
    lines: Vec<String>,
    limit: usize,
    modal: BTreeMap<&'static str, String>,
    /// The program's geometry tolerance (circular word selection budget).
    pub geometry_tolerance_mm: f64,
    /// Optional setup tolerance in mm (for turning setups, `TurningJob::tolerance_mm`).
    /// Bounds circular word selection to `min(machine.tolerance_mm, setup_tolerance_mm)`.
    pub setup_tolerance_mm: Option<f64>,
    /// The decoded controller position before the event being written.
    pub position_mm: Option<Vec3>,
    /// The source event a (possibly lowered) motion was taken from.
    pub source_event: Option<Event>,
    /// The operation currently being posted (for dwell refusals that name it).
    pub operation: Option<String>,
    spindle_on: bool,
    /// The beam is fired (`Event::Beam`/`Event::BeamMark` on, not yet off).
    beam_on: bool,
    /// The beam process the controller is in (`beam_mark = "mode"`): marking
    /// (true), cutting (false) or not yet selected by this program.
    beam_marking: Option<bool>,
    coolant_mode: Coolant,
    css: bool,
    rpm: f64,
    spindle_direction: Option<SpindleDirection>,
    feed_rev: Option<f64>,
    pending_compensation: Option<Vec<String>>,
    cycle_open: bool,
    cycle_initial: Option<f64>,
    /// The plane the last plane code selected. Plane selection is modal
    /// (G17/G18/G19, modal group 2: LinuxCNC G-code reference, "Modal
    /// Groups"), so a code is written only for a change (#204); canned
    /// cycles drill along Z only in G17 (#183).
    plane: Option<crate::motion::Plane>,
    covered: u32,
    /// The moves still covered are a probing cycle's (none of its events
    /// may be written separately).
    covered_probe: bool,
    tool_setting: Option<ToolSetting>,
    /// Each program tool's cutter radius (a probe's stylus ball), by id:
    /// probing cycles are laid out from them.
    pub radii: BTreeMap<String, f64>,
    work_offset: Option<u32>,
    /// The next LinuxCNC O-word label for a protected probe move.
    probe_label: u32,
    /// Per work axis: still where the controller placed it (the start pose,
    /// or a tool change's machine position), with no block written since
    /// that names it (`PostProcessor._placed`). Set by `call` from the
    /// blocks each hook writes.
    placed: [bool; 3],
    /// A lathe T word has been written: a later one changes the tool (and,
    /// under `tool_change_tip_within_mm`, is followed by its regroup rapid).
    lathe_tool_mounted: bool,
}

/// `PostProcessor.version`/`GCodePost.version` of the Python post this one
/// follows.
pub const VERSION: &str = "2";
pub const CARVERA_VERSION: &str = "carvera-nominal-2";
pub const HAAS_VERSION: &str = "haas-ngc-2020-2";

fn invalid_block(line: &str) -> bool {
    line.bytes()
        .any(|b| !(b == b'\t' || (0x20..=0x7e).contains(&b)))
}
fn direction_name(d: SpindleDirection) -> &'static str {
    match d {
        SpindleDirection::Cw => "cw",
        SpindleDirection::Ccw => "ccw",
    }
}
fn coolant_name(c: Coolant) -> &'static str {
    match c {
        Coolant::Off => "off",
        Coolant::Flood => "flood",
        Coolant::Mist => "mist",
    }
}
pub(crate) fn cycle_effect(cycle: DrillCycle) -> &'static str {
    match cycle {
        DrillCycle::Drill => "drill_cycle",
        DrillCycle::Dwell => "drill_dwell_cycle",
        DrillCycle::Peck => "peck_cycle",
        DrillCycle::ChipBreak => "chip_break_cycle",
        DrillCycle::Bore => "bore_cycle",
        DrillCycle::BoreDwell => "bore_dwell_cycle",
        DrillCycle::BoreStop => "bore_stop_cycle",
        DrillCycle::FineBore => "fine_bore_cycle",
    }
}
/// Python's `str.rstrip(chars)`.
fn rstrip(s: &str, c: char) -> &str {
    s.trim_end_matches(c)
}
/// Whether two edge angles differ by more than 1e-9 degrees (any turn).
fn edge_differs(a: f64, b: f64) -> bool {
    let d = ((a - b + 180.).rem_euclid(360.) - 180.).abs();
    d.is_nan() || d > 1e-9
}
/// Python's `format(value, 'g')` for the feeds in refusal messages: six
/// significant digits, without trailing zeros.
fn format_g(value: f64) -> String {
    format!("{:.5e}", value)
        .parse::<f64>()
        .map_or_else(|_| value.to_string(), |v| v.to_string())
}
/// Decimal seconds for a whole number of controller ticks. The shortest
/// decimal step has at most 17 significant digits and the dialect bounds
/// the tick count to 2^53, so their integer product fits in u128.
fn dwell_seconds_text(step: f64, ticks: u64) -> String {
    let decimal = step.to_string();
    let (whole, fraction) = decimal.split_once('.').unwrap_or((&decimal, ""));
    let coefficient: u128 = format!("{whole}{fraction}")
        .parse()
        .expect("finite decimal step <= 1");
    let digits = fraction.len();
    let product = coefficient * u128::from(ticks);
    let mut text = format!("{product:0width$}", width = digits + 1);
    text.insert(text.len() - digits, '.');
    text.trim_end_matches('0').to_owned()
}
/// The part of a block every decoder reads: before its first `;` and, when
/// the dialect makes them comments, outside parentheses. None for
/// unbalanced parentheses, which no decoder accepts (Python `_uncommented`).
fn uncommented(line: &str, parentheses: bool) -> Option<String> {
    let body = line.split(';').next().unwrap_or("");
    if !parentheses {
        return Some(body.to_string());
    }
    let (mut out, mut depth) = (String::new(), 0usize);
    for ch in body.chars() {
        match ch {
            '(' => depth += 1,
            ')' => depth = depth.checked_sub(1)?,
            _ if depth == 0 => out.push(ch),
            _ => {}
        }
    }
    (depth == 0).then_some(out)
}
/// The work axes a block may write: those whose address letter appears in
/// it outside a comment, the rule of the machine check (`axis_words` in
/// `machine::session`). Any other appearance of the letter counts too, which
/// only writes more words. Unbalanced parentheses count every axis.
fn axis_words(line: &str, d: &super::machine::Dialect) -> [bool; 3] {
    let Some(body) = uncommented(line, d.parentheses_comments) else {
        return [true; 3];
    };
    let body = body.to_uppercase();
    std::array::from_fn(|k| d.axes.get(k).is_some_and(|a| body.contains(a.as_str())))
}
/// Whether a block of a tool-change hook makes the change: the M6 word
/// (`tool_change = "m6"`), or the T word that changes the tool itself.
fn changes_tool(line: &str, d: &super::machine::Dialect) -> bool {
    let Some(body) = uncommented(line, d.parentheses_comments) else {
        return false;
    };
    if d.tool_change == "m6" {
        let Ok(code) = d.code("tool_change") else {
            return false;
        };
        return body.split_whitespace().any(|w| w == code);
    }
    let t = d.tool_word.as_str();
    body.split_whitespace().any(|w| {
        w.strip_prefix(t)
            .is_some_and(|rest| rest.starts_with(|c: char| c.is_ascii_digit()))
    })
}

impl DefaultPost {
    pub fn new(machine: Machine) -> Self {
        Self {
            machine,
            lines: vec![],
            limit: 8,
            modal: BTreeMap::new(),
            geometry_tolerance_mm: 1e-6,
            setup_tolerance_mm: None,
            position_mm: None,
            source_event: None,
            operation: None,
            spindle_on: false,
            beam_on: false,
            beam_marking: None,
            coolant_mode: Coolant::Off,
            css: false,
            rpm: 0.,
            spindle_direction: None,
            feed_rev: None,
            pending_compensation: None,
            cycle_open: false,
            plane: None,
            cycle_initial: None,
            covered: 0,
            covered_probe: false,
            tool_setting: None,
            radii: BTreeMap::new(),
            work_offset: None,
            probe_label: 100,
            placed: [false; 3],
            lathe_tool_mounted: false,
        }
    }
    pub fn machine(&self) -> &Machine {
        &self.machine
    }

    fn emit(&mut self, words: &[&str]) -> Result<(), String> {
        let line = words
            .iter()
            .filter(|w| !w.is_empty())
            .copied()
            .collect::<Vec<_>>()
            .join(" ");
        if matches!(self.machine.controller, Some(Controller::Carvera(_))) {
            if ["G17", "G18", "G19"].contains(&line.as_str())
                && self.modal("carvera_plane", &line).is_none()
            {
                return Ok(());
            }
            // Switch.cpp changes air immediately; Carvera.cps drains queued
            // motion before both on and off. Keep every air hook synchronized.
            if line == "M7" || line == "M9" {
                self.emit(&["M400"])?;
            }
        }
        if self.lines.len() >= self.limit || line.len() > 1024 || invalid_block(&line) {
            return Err("post hook output exceeds block/ASCII/1024byte limit".into());
        }
        // A block that is a plane code alone makes that plane the active one,
        // whichever hook wrote it.
        if let Some(c) = self.machine.dialect.commands.iter().find(|c| {
            c.code == line && matches!(c.effect.as_str(), "plane_xy" | "plane_xz" | "plane_yz")
        }) {
            use crate::motion::Plane;
            self.plane = Some(match c.effect.as_str() {
                "plane_xy" => Plane::Xy,
                "plane_xz" => Plane::Xz,
                _ => Plane::Yz,
            });
        }
        self.lines.push(line);
        Ok(())
    }
    /// Write the plane's code unless that plane is already active
    /// (`GCodePost.select_plane`). The decoder keeps its own plane from the
    /// blocks it reads and decodes every arc in it, so an omitted code that
    /// was needed gives an arc that differs from the plan and is refused.
    fn select_plane(&mut self, plane: crate::motion::Plane) -> Result<(), String> {
        if self.plane != Some(plane) {
            let effect = format!("plane_{}", super::decode::plane_name(plane));
            let code = self.machine.dialect.code(&effect)?.to_string();
            self.emit(&[&code])?;
            self.plane = Some(plane);
        }
        Ok(())
    }
    fn emit_owned(&mut self, words: Vec<String>) -> Result<(), String> {
        let refs: Vec<&str> = words.iter().map(String::as_str).collect();
        self.emit(&refs)
    }
    /// `PostProcessor.number`.
    pub fn number(&self, value: f64, dimensional: bool) -> Result<String, String> {
        if !value.is_finite() || value.abs() > 1e6 {
            return Err("invalid post number".into());
        }
        let value = value / if dimensional { self.machine.unit() } else { 1. };
        let text = format!("{value:.*}", self.machine.decimals as usize);
        let text = rstrip(rstrip(&text, '0'), '.');
        Ok(if text.is_empty() || text == "-0" {
            "0".into()
        } else {
            text.into()
        })
    }
    pub fn word(&self, address: &str, value: f64, dimensional: bool) -> Result<String, String> {
        Ok(format!("{address}{}", self.number(value, dimensional)?))
    }
    /// `PostProcessor.words` with the standard numeric helper (diameter X on
    /// lathes).
    pub fn words(
        &self,
        addresses: &[&str],
        values: &[f64],
        dimensional: bool,
    ) -> Result<Vec<String>, String> {
        self.words_at(addresses, values, dimensional, self.machine.decimals)
    }
    /// `words` at `decimals` (a thread lead at the machine's
    /// `thread_lead_decimals`), every other rule of the word the same.
    fn words_at(
        &self,
        addresses: &[&str],
        values: &[f64],
        dimensional: bool,
        decimals: u32,
    ) -> Result<Vec<String>, String> {
        let d = &self.machine.dialect;
        let mut values = values.to_vec();
        if d.x_diameter && dimensional {
            for (a, v) in addresses.iter().zip(values.iter_mut()) {
                if *a == d.axes[0] {
                    *v *= 2.;
                }
            }
        }
        let unit = if dimensional { self.machine.unit() } else { 1. };
        let mut words = crate::post_decode::format_words(
            &addresses.concat(),
            &values,
            unit,
            decimals as usize,
        )?;
        match &self.machine.controller {
            Some(Controller::HaasNGC(_)) if dimensional => {
                for w in &mut words {
                    if !w.contains('.') {
                        w.push('.');
                    }
                }
            }
            None | Some(Controller::HaasNGC(_)) | Some(Controller::Carvera(_)) => {}
        }
        Ok(words)
    }
    fn modal(&mut self, group: &'static str, word: &str) -> Option<String> {
        if self.modal.get(group).map(String::as_str) == Some(word) {
            return None;
        }
        self.modal.insert(group, word.to_string());
        Some(word.to_string())
    }
    fn comment(&mut self, text: &str) -> Result<(), String> {
        self.emit(&[&format!("; {text}")])
    }

    /// `PostProcessor._call`: run one hook and return its blocks.
    pub fn call(&mut self, hook: Hook<'_>, limit: usize) -> Result<Vec<String>, String> {
        self.lines.clear();
        self.limit = limit;
        let name = hook_name(&hook);
        if self.covered > 0 && self.covered_probe {
            // A written probing cycle carries all its moves.
            if name != "on_motion" {
                return Err("a probing cycle covers only its own moves".into());
            }
            self.covered -= 1;
            if self.covered == 0 {
                self.covered_probe = false;
            }
            return Ok(vec![]);
        }
        if name == "on_probe" {
            self.limit = 1024;
        }
        if self.covered > 0 {
            // A written canned cycle carries the moves and dwell of its hole.
            if !["on_motion", "on_dwell", "on_spindle", "on_spindle_orient"].contains(&name) {
                return Err("a canned cycle covers only the moves, dwell and spindle stop/restart of its hole".into());
            }
            if let Hook::Event(Event::SpindleOrient { edge_angle_deg }) = hook {
                let edge = self.machine.dialect.oriented_edge_deg.unwrap_or(f64::NAN);
                if edge_differs(*edge_angle_deg, edge) {
                    return Err(format!(
                        "the operation's fine-bore edge_angle_deg {edge_angle_deg} differs from this machine's oriented_edge_deg {edge}"
                    ));
                }
            }
            self.covered -= 1;
            return Ok(vec![]);
        }
        if self.cycle_open && name != "on_cycle" {
            let code = self.machine.dialect.code("cycles_off")?.to_string();
            self.emit(&[&code])?;
            self.cycle_open = false;
        }
        if let Hook::Event(Event::ToolChange {
            tool,
            number,
            length_register,
            ..
        }) = &hook
        {
            // The active tool's table entry (its D register).
            self.tool_setting = self
                .machine
                .tools
                .iter()
                .find(|t| {
                    t.tool == *tool && t.number == *number && t.length_register == *length_register
                })
                .cloned();
        }
        match hook {
            Hook::Begin { tolerance_mm } => self.on_begin(tolerance_mm)?,
            Hook::Finish => self.on_finish()?,
            Hook::Event(event) => self.on_event(event)?,
        }
        self.track_placed(name, &[]);
        if self.lines.is_empty()
            && name != "on_cycle"
            && !(name == "on_cutter_compensation" && self.machine.dialect.compensation_with_move)
        {
            return Err(format!("{name} emitted no blocks"));
        }
        Ok(self.lines.clone())
    }

    /// `PostProcessor._track_placed`: which axes are still where the
    /// controller placed them after the blocks the hook `name` wrote.
    ///
    /// At the program start the controller holds every axis where it is
    /// (the header moves none: the engine refuses one that does). A tool
    /// change whose declared mode moves axes to machine positions places
    /// those axes again, at its change block. Any block that names an axis
    /// word commands that axis to a work position, through the controller's
    /// actual work offset, so the axis leaves that state. A probing cycle's
    /// macros move axes their blocks need not name: it leaves every axis
    /// commanded. A block the decoder read as moving no axis (`held`, one
    /// flag per block, empty for none: `post::Line::holds_axes`) names its
    /// axes as parameters, not words that command them.
    fn track_placed(&mut self, name: &str, held: &[bool]) {
        match name {
            "on_begin" => self.placed = [true; 3],
            "on_probe" => self.placed = [false; 3],
            _ => {
                let d = &self.machine.dialect;
                let places: &[usize] = match self.machine.tool_change_position_mode.as_str() {
                    "z_home" => &[2],
                    // A lathe's preserve_carriage moves no axis and puts
                    // each under the new tool's offset: no block has
                    // commanded them in the new tool's coordinates (#416).
                    "table" | "preserve_carriage" => &[0, 1, 2],
                    _ => &[],
                };
                for (i, line) in self.lines.iter().enumerate() {
                    if held.get(i).copied().unwrap_or(false) {
                        continue;
                    }
                    if name == "on_tool_change" && changes_tool(line, d) {
                        for &i in places {
                            self.placed[i] = true;
                        }
                    }
                    for (placed, written) in self.placed.iter_mut().zip(axis_words(line, d)) {
                        if written {
                            *placed = false;
                        }
                    }
                }
            }
        }
    }

    /// Which work axes are still where the controller placed them.
    pub fn placed(&self) -> [bool; 3] {
        self.placed
    }

    /// `PostProcessor._hold_placed`: after the decoder read the blocks the
    /// last `call` wrote for `hook`, track them again from `before` (the
    /// state before that call) leaving out the blocks it held, as the
    /// machine check does.
    pub fn hold_placed(&mut self, hook: Hook<'_>, before: [bool; 3], held: &[bool]) {
        if held.contains(&true) {
            self.placed = before;
            self.track_placed(hook_name(&hook), held);
        }
    }

    fn on_event(&mut self, event: &Event) -> Result<(), String> {
        let d = self.machine.dialect.clone();
        match event {
            Event::Motion { motion } => self.on_motion(motion),
            Event::WorkOffset { number } => {
                self.work_offset = Some(u32::from(*number));
                let code = d
                    .work_offsets
                    .get((*number as usize).wrapping_sub(1))
                    .ok_or("work offset absent from dialect")?;
                self.emit(&[code])
            }
            Event::ToolChange {
                number,
                length_register,
                position_after_mm,
                ..
            } => {
                if let Some(Controller::Carvera(_)) = &self.machine.controller {
                    self.emit(&["G53 G0 Z-3"])?;
                    return self.emit(&[&format!("T{number}"), "M6"]);
                }
                if d.tool_change == "lathe_t" {
                    if !((1..=99).contains(number) && (1..=99).contains(length_register)) {
                        return Err("T<nn><oo> needs a tool and an offset number of 1..99".into());
                    }
                    self.emit(&[&format!("{}{number:02}{length_register:02}", d.tool_word)])?;
                    if self.machine.tool_change_tip_within_mm.is_some() && self.lathe_tool_mounted {
                        // The T word moved no axis and the new tool's point
                        // is known only to be within the machine's stated
                        // bound of where the old one's was (#421): regroup.
                        // One rapid of X and Z to where the plan starts this
                        // tool (the start position), both words written
                        // whatever the last block said. (The program's first
                        // tool is the one mounted at the start.)
                        let mut block = vec![d.code("rapid")?.to_string()];
                        block.extend(self.words(
                            &[d.axes[0].as_str(), d.axes[2].as_str()],
                            &[position_after_mm[0], position_after_mm[2]],
                            true,
                        )?);
                        self.emit_owned(block)?;
                    }
                    self.lathe_tool_mounted = true;
                    return Ok(());
                }
                self.emit(&[&format!("{}{number}", d.tool_word)])?;
                if d.tool_change == "m6" {
                    self.emit(&[d.code("tool_change")?])?;
                }
                if d.length_activation == "explicit" {
                    self.emit(&[
                        d.code("length_on")?,
                        &format!("{}{length_register}", d.length_word),
                    ])
                } else {
                    self.emit(&[&format!("{}{length_register}", d.length_word)])
                }
            }
            Event::Spindle { rpm, direction } => {
                if *rpm != 0. && self.css {
                    // Out of constant surface speed first: S is an rpm again.
                    self.emit(&[d.code("rpm_mode")?])?;
                    self.css = false;
                }
                if *rpm == 0. {
                    self.emit(&[d.code("spindle_off")?])?;
                } else {
                    let code = d.code(&format!("spindle_{}", direction_name(*direction)))?;
                    let s = self.word(&d.speed_word, *rpm, false)?;
                    self.emit(&[code, &s])?;
                }
                self.spindle_on = *rpm != 0.;
                self.beam_on = false;
                self.rpm = *rpm;
                if *rpm != 0. {
                    self.spindle_direction = Some(*direction);
                }
                Ok(())
            }
            Event::Coolant { mode } => {
                // M9 to stop, or before switching between two active modes.
                let current = self.coolant_mode;
                if *mode == Coolant::Off || !(current == Coolant::Off || current == *mode) {
                    self.emit(&[d.code("coolant_off")?])?;
                }
                if *mode != Coolant::Off {
                    self.emit(&[d.code(coolant_name(*mode))?])?;
                }
                self.coolant_mode = *mode;
                Ok(())
            }
            Event::Stop { optional } => {
                self.emit(&[d.code(if *optional { "optional_stop" } else { "stop" })?])
            }
            Event::CutterCompensation {
                amount_mm: Some(_), ..
            } => Err("the Rust default post writes cutter compensation with a D register (wear) only: post compensation=\"control\" with a Python post whose dialect declares compensation_amount_word".into()),
            Event::CutterCompensation { side, .. } => self.on_cutter_compensation(*side),
            Event::Probe { cycle, covers } => self.on_probe(cycle, *covers),
            Event::Beam { power_percent } => {
                if matches!(self.machine.controller, Some(Controller::Carvera(_))) {
                    return Err(
                        "Carvera reference supports milling only; beam control is not declared"
                            .into(),
                    );
                }
                let s_max = d.beam_s_max.ok_or(
                    "this dialect declares no beam (beam_s_max): it cannot post plasma or laser cutting",
                )?;
                if *power_percent == 0. {
                    self.emit(&[d.code("spindle_off")?])?;
                    self.spindle_on = false;
                    self.beam_on = false;
                    return Ok(());
                }
                // After marking (or at the program's first cut) the cutting
                // process is stated before the beam fires.
                if d.beam_mark.as_deref() == Some("mode") && self.beam_marking != Some(false) {
                    self.emit(&[d.code("cut_mode")?])?;
                    self.beam_marking = Some(false);
                }
                let s = self.word(&d.speed_word, power_percent * s_max / 100., false)?;
                self.emit(&[d.code(&d.beam_effect)?, &s])?;
                self.spindle_on = true;
                self.beam_on = true;
                Ok(())
            }
            Event::BeamStart { .. } => Err(
                "this dialect declares no start in open material (an edge or gap start needs a controller code that fires without a touch-off or a pierce height); plan without edge_starts or post with a post whose machine declares one"
                    .into(),
            ),
            Event::BeamMark { power_percent } => {
                if matches!(self.machine.controller, Some(Controller::Carvera(_))) {
                    return Err(
                        "Carvera reference supports milling only; beam control is not declared"
                            .into(),
                    );
                }
                let s_max = d.beam_s_max.ok_or(
                    "this dialect declares no beam (beam_s_max): it cannot post plasma or laser cutting",
                )?;
                let Some(mark) = d.beam_mark.as_deref() else {
                    return Err(
                        "this dialect declares no beam marking (beam_mark): declare how the machine marks ('power', or 'mode' with its mark_mode and cut_mode codes)"
                            .into(),
                    );
                };
                if mark == "mode" && self.beam_marking != Some(true) {
                    self.emit(&[d.code("mark_mode")?])?;
                    self.beam_marking = Some(true);
                }
                let s = self.word(&d.speed_word, power_percent * s_max / 100., false)?;
                self.emit(&[d.code(&d.beam_effect)?, &s])?;
                self.spindle_on = true;
                self.beam_on = true;
                Ok(())
            }
            Event::HeightControl { on } => {
                let effect = if *on {
                    "height_control_on"
                } else {
                    "height_control_off"
                };
                if !d.declares(effect) {
                    return Err(
                        "this dialect declares no torch height control (height_control_on/off)"
                            .into(),
                    );
                }
                match &d.height_control_word {
                    Some(w) => self.emit(&[d.code(effect)?, w]),
                    None => self.emit(&[d.code(effect)?]),
                }
            }
            Event::SurfaceSpeed {
                m_min,
                max_rpm,
                direction,
            } => {
                if !d.declares("css_on") {
                    return Err(
                        "this dialect declares no constant surface speed (css_on, e.g. G96)".into(),
                    );
                }
                let speed = m_min
                    / if self.machine.output_units == "inch" {
                        0.3048
                    } else {
                        1.
                    };
                let limit_word = d.css_limit_word.as_deref().unwrap_or(&d.speed_word);
                let limit = self.word(limit_word, *max_rpm, false)?;
                if d.declares("css_limit") {
                    self.emit(&[d.code("css_limit")?, &limit])?;
                }
                let s = self.word(&d.speed_word, speed, false)?;
                let spindle = d.code(&format!("spindle_{}", direction_name(*direction)))?;
                if d.declares("css_limit") {
                    self.emit(&[d.code("css_on")?, &s, spindle])?;
                } else {
                    self.emit(&[d.code("css_on")?, &limit, &s, spindle])?;
                }
                self.spindle_on = true;
                self.beam_on = false;
                self.css = true;
                self.rpm = *max_rpm;
                self.spindle_direction = Some(*direction);
                Ok(())
            }
            Event::FeedPerRev { mm_rev } => {
                let m = &self.machine;
                if *mm_rev == 0. {
                    self.emit(&[d.code("feed_per_minute")?])?;
                    self.feed_rev = None;
                    return Ok(());
                }
                if !d.declares("feed_per_rev") {
                    return Err(
                        "this dialect declares no feed per revolution (feed_per_rev, e.g. G95)"
                            .into(),
                    );
                }
                if m.schedule_post_feeds {
                    return Err(
                        "feeds per revolution are not rescheduled per minute: post without schedule_post_feeds".into(),
                    );
                }
                let word = self.word(&d.feed_word, *mm_rev, true)?;
                let written: f64 = word[d.feed_word.len()..]
                    .parse::<f64>()
                    .map_err(|e| e.to_string())?
                    * m.unit();
                if (written - mm_rev).abs() > m.feed_tolerance_mm_min / m.max_spindle_rpm.max(1.) {
                    return Err(format!(
                        "feed per revolution {mm_rev} mm is written {word}: not within the feed tolerance at {} rpm; use a feed representable at {} decimals ({}): the nearest is {} mm",
                        m.max_spindle_rpm,
                        m.decimals,
                        m.output_units,
                        (written * 1e9).round() / 1e9
                    ));
                }
                self.emit(&[d.code("feed_per_rev")?, &word])?;
                self.feed_rev = Some(*mm_rev);
                Ok(())
            }
            Event::SpindleOrient { edge_angle_deg } => {
                let Some(edge) = d.oriented_edge_deg.filter(|_| d.declares("spindle_orient"))
                else {
                    return Err("this dialect declares no oriented spindle stop (spindle_orient, oriented_edge_deg): fine boring cannot be posted".into());
                };
                if edge_differs(*edge_angle_deg, edge) {
                    return Err(format!(
                        "the operation's fine-bore edge_angle_deg {edge_angle_deg} differs from this machine's oriented_edge_deg {edge}"
                    ));
                }
                self.emit(&[d.code("spindle_orient")?])?;
                self.spindle_on = false;
                self.beam_on = false;
                Ok(())
            }
            Event::Dwell { seconds } => {
                if self.beam_on && d.beam_effect == "spindle_ccw" {
                    // The beam is off while the machine stands still (#488,
                    // `Dialect::dark_dwell`): refused, not written as a dwell
                    // that pierces nothing.
                    let prefix = self
                        .operation
                        .as_deref()
                        .map_or(String::new(), |op| format!("{op}: "));
                    return Err(format!("{prefix}{}", d.dark_dwell(*seconds)?));
                }
                let text = self.dwell_value(*seconds, false)?;
                self.emit(&[d.code("dwell")?, &format!("{}{text}", d.dwell_word)])
            }
            Event::Cycle { .. } => self.on_cycle(event),
        }
    }

    /// `GCodePost.on_probe`: a probing cycle as the dialect's probing
    /// blocks, LinuxCNC G38.x (`g38`) or Renishaw Inspection Plus macro
    /// calls (`inspection_plus`). The blocks carry every move it covers.
    fn on_probe(&mut self, cycle: &ProbeCycle, covers: u32) -> Result<(), String> {
        let back_end = self.machine.dialect.probing.clone().ok_or(
            "this machine's dialect declares no probing back end: GCodeDialect(probing='g38') for \
             LinuxCNC G38.x or probing='inspection_plus' for Renishaw Inspection Plus macros",
        )?;
        let no_tool = "a probing cycle needs an active tool from the machine table";
        let setting = self.tool_setting.as_ref().ok_or(no_tool)?;
        let radius = *self.radii.get(&setting.tool).ok_or(no_tool)?;
        let start = cycle.start(radius)?;
        let legs = cycle.legs(radius)?;
        let position = self.position_mm;
        let Some(position) = position.filter(|p| {
            (0..3).map(|k| (p[k] - start[k]).abs()).fold(0., f64::max) <= self.machine.tolerance_mm
        }) else {
            return Err(format!(
                "a probing cycle starts at {start:?}, not at {position:?}"
            ));
        };
        let lines = if back_end == "g38" {
            self.probe_g38(cycle, &legs, radius, position)?
        } else {
            self.probe_inspection_plus(cycle, &legs, position)?
        };
        for line in lines {
            self.emit(&[&line])?;
        }
        self.covered = covers;
        self.covered_probe = true;
        Ok(())
    }

    /// The axis words of a probing move from `position` to `end`.
    fn changed(&self, position: Vec3, end: Vec3) -> Result<Vec<String>, String> {
        let d = &self.machine.dialect;
        let axes: Vec<usize> = (0..3).filter(|&i| end[i] != position[i]).collect();
        if axes.is_empty() {
            return Err("a probing move has zero length".into());
        }
        let names: Vec<&str> = axes.iter().map(|&i| d.axes[i].as_str()).collect();
        let values: Vec<f64> = axes.iter().map(|&i| end[i]).collect();
        self.words(&names, &values, true)
    }

    fn feed_words(&self, feed: Option<f64>) -> Result<Vec<String>, String> {
        let feed = feed.ok_or("a probing move needs its feed")?;
        self.words(&[&self.machine.dialect.feed_word], &[feed], true)
    }

    /// `GCodePost._probe_g38`: LinuxCNC 2.9 (docs/src/gcode/g-code.adoc
    /// G38.n, G10 L1/L2/L10; overview.adoc numbered parameters). Protected
    /// moves: G38.3, then abort if #5070 = 1 (tripped). Measuring moves:
    /// G38.2 to search_mm beyond the expected contact, which errors if
    /// nothing is touched; the error of each touch is #506x minus the
    /// expected tip coordinate.
    fn probe_g38(
        &mut self,
        cycle: &ProbeCycle,
        legs: &[Leg],
        radius: f64,
        position: Vec3,
    ) -> Result<Vec<String>, String> {
        let d = self.machine.dialect.clone();
        let mut out = vec![];
        let search = cycle.search_mm;
        let mut touches: Vec<usize> = vec![];
        let mut pos = position;
        let mut i = 0;
        while i < legs.len() {
            let Leg {
                kind,
                mut end,
                feed_mm_min: feed,
            } = legs[i];
            match kind {
                MoveKind::ProbePosition => {
                    let label = self.probe_label;
                    self.probe_label += 1;
                    let mut words = vec!["G38.3".to_string()];
                    words.extend(self.changed(pos, end)?);
                    words.extend(self.feed_words(feed)?);
                    out.push(words.join(" "));
                    out.push(format!("O{label} IF [#5070 NE 0]"));
                    out.push("(ABORT, camlib: protected probe move obstructed)".into());
                    out.push(format!("O{label} ENDIF"));
                }
                MoveKind::ProbeMeasure => {
                    let touch = legs.get(i + 1).copied();
                    let Some(touch) =
                        touch.filter(|t| t.kind == MoveKind::ProbeTouch && t.feed_mm_min == feed)
                    else {
                        return Err("a measuring move continues into its touch".into());
                    };
                    let contact = touch.end;
                    let axis = (0..3)
                        .find(|&k| contact[k] != pos[k])
                        .ok_or("a measuring move has zero length")?;
                    let direction = if contact[axis] > pos[axis] { 1. } else { -1. };
                    let target = contact[axis] + direction * search;
                    touches.push(axis);
                    let mut words = vec!["G38.2".to_string()];
                    words.extend(self.words(&[&d.axes[axis]], &[target], true)?);
                    words.extend(self.feed_words(feed)?);
                    out.push(words.join(" "));
                    out.push(format!(
                        "#<probe{}> = [#{} {} {}]",
                        touches.len(),
                        5061 + axis,
                        if contact[axis] < 0. { "+" } else { "-" },
                        self.number(contact[axis].abs(), true)?
                    ));
                    end = contact;
                    i += 1;
                }
                MoveKind::ProbeReturn => {
                    let mut words = vec!["G1".to_string()];
                    words.extend(self.changed(pos, end)?);
                    words.extend(self.feed_words(feed)?);
                    out.push(words.join(" "));
                }
                MoveKind::Rapid => {
                    let mut words = vec!["G0".to_string()];
                    words.extend(self.changed(pos, end)?);
                    out.push(words.join(" "));
                }
                other => return Err(format!("unexpected probing move {other:?}")),
            }
            pos = end;
            i += 1;
        }
        match cycle.result {
            ProbeResult::WorkOffset { number } => {
                let active = self
                    .work_offset
                    .ok_or("probing a work offset needs the active work offset selected first")?;
                let mut words = vec!["G10 L2".to_string(), format!("P{number}")];
                for (axis, letter) in d.axes.iter().enumerate().take(3) {
                    let used: Vec<usize> = touches
                        .iter()
                        .enumerate()
                        .filter(|(_, a)| **a == axis)
                        .map(|(k, _)| k + 1)
                        .collect();
                    let error = match used.as_slice() {
                        [] => continue,
                        [one] => format!("#<probe{one}>"),
                        [a, b] => format!("[#<probe{a}> + #<probe{b}>] / 2"),
                        _ => return Err("at most two touches along one axis".into()),
                    };
                    words.push(format!(
                        "{}[#{} + {error}]",
                        letter,
                        5201 + 20 * active as usize + axis
                    ));
                }
                out.push(words.join(" "));
            }
            ProbeResult::ToolLength { register } => {
                out.push(format!(
                    "G10 L10 P{register} {}[#5422 - #<probe1>]",
                    d.axes[2]
                ));
                out.push(format!(
                    "{} {}{register}",
                    d.code("length_on")?,
                    d.length_word
                ));
            }
            ProbeResult::ToolRadius { register } => {
                out.push(format!(
                    "G10 L1 P{register} R[{} + [#<probe1> - #<probe2>] / 2]",
                    self.number(radius, true)?
                ));
            }
        }
        Ok(out)
    }

    /// `GCodePost._macro`: a G65 argument with its decimal point, as the
    /// Inspection Plus examples write them (H-2000-6031:
    /// "G65P9814D50.Z-10.S2.R10.").
    fn macro_number(&self, value: f64) -> Result<String, String> {
        let text = self.number(value, true)?;
        Ok(if text.contains('.') { text } else { text + "." })
    }

    /// `GCodePost._probe_inspection_plus`: Renishaw Inspection Plus
    /// (H-2000-6031 chapters 5 and 7). O9810 protected positioning (X Y Z
    /// F), O9811 single surface (X, Y or Z: the surface position), O9812
    /// pocket (X or Y: its width), O9814 bore (D), O9815 inside corner (X Y:
    /// the corner), each with S (work offset S1..S6 = G54..G59; "New work
    /// offset = active work offset + error") and Q (overtravel: the search
    /// beyond the expected position).
    fn probe_inspection_plus(
        &self,
        cycle: &ProbeCycle,
        legs: &[Leg],
        position: Vec3,
    ) -> Result<Vec<String>, String> {
        let d = &self.machine.dialect;
        let feature = &cycle.feature;
        let calls = match feature {
            ProbeFeature::Surface { .. } => 1,
            ProbeFeature::OutsideCorner { .. } => 1,
            ProbeFeature::InsideCorner { .. } => 2,
            ProbeFeature::Bore { .. } => 4,
            ProbeFeature::Pocket { .. } => 2,
            other => {
                let name = match other {
                    ProbeFeature::Boss { .. } => "boss",
                    ProbeFeature::Web { .. } => "web",
                    ProbeFeature::ToolLength { .. } => "tool_length",
                    _ => "tool_diameter",
                };
                return Err(format!(
                    "{name} probing is not modelled for the Inspection Plus macros: their moves around a boss or web \
                     (O9814/O9812 with Z and R) and their tool setting cycles are not taken from a source here; \
                     post it with probing=\"g38\" or split it into single surfaces"
                ));
            }
        };
        let ProbeResult::WorkOffset { number } = cycle.result else {
            return Err("Inspection Plus cycles correct a work offset (S1..S6)".into());
        };
        if !(1..=6).contains(&number) {
            return Err(
                "Inspection Plus S1..S6 correct G54..G59; this cycle corrects another work offset"
                    .into(),
            );
        }
        let fast = d
            .probe_fast_feed_mm_min
            .ok_or("Inspection Plus probing needs the installed fast feed #119")?;
        let z_surface = matches!(
            feature,
            ProbeFeature::Surface {
                axis: crate::probe::Axis::Z,
                ..
            }
        );
        let (measure, back) = (0.6 * fast, if z_surface { 0.6 } else { 1. } * fast);
        let tolerance = self.machine.feed_tolerance_mm_min;
        if (cycle.measure_feed_mm_min - measure).abs() > tolerance
            || (cycle.return_feed_mm_min - back).abs() > tolerance
        {
            return Err(format!(
                "Inspection Plus measures at 0.6 x the fast feed #119 ({} mm/min) and moves back at \
                 {} mm/min (#119{}): set measure_feed_mm_min and return_feed_mm_min to those",
                format_g(measure),
                format_g(back),
                if z_surface { " x 0.6 in Z" } else { " in XY" }
            ));
        }
        let tail = format!("S{number}. Q{}", self.macro_number(cycle.search_mm)?);
        let mut out = vec![];
        if d.probe_switching {
            out.push("G65 P9832".to_string());
        }
        let mut pos = position;
        let mut i = 0;
        while i < legs.len() {
            let leg = legs[i];
            if leg.kind == MoveKind::ProbePosition {
                let mut words = vec!["G65 P9810".to_string()];
                for (k, (&end, &at)) in leg.end.iter().zip(pos.iter()).enumerate() {
                    if end != at {
                        words.push(format!("{}{}", d.axes[k], self.macro_number(end)?));
                    }
                }
                let feed = leg.feed_mm_min.ok_or("a probing move needs its feed")?;
                words.push(format!("{}{}", d.feed_word, self.macro_number(feed)?));
                out.push(words.join(" "));
                pos = leg.end;
                i += 1;
                continue;
            }
            if leg.kind != MoveKind::ProbeMeasure {
                return Err(format!("unexpected probing move {:?}", leg.kind));
            }
            let group = &legs[i..(i + 3 * calls).min(legs.len())];
            let pattern = [
                MoveKind::ProbeMeasure,
                MoveKind::ProbeTouch,
                MoveKind::ProbeReturn,
            ];
            if group.len() != 3 * calls
                || group
                    .iter()
                    .enumerate()
                    .any(|(k, g)| g.kind != pattern[k % 3])
            {
                return Err("an Inspection Plus call covers whole touches".into());
            }
            let axis = (0..3)
                .find(|&k| group[1].end[k] != pos[k])
                .ok_or("a measuring move has zero length")?;
            let call = match feature {
                ProbeFeature::Surface { surface_mm, .. } => {
                    format!(
                        "G65 P9811 {}{}",
                        d.axes[axis],
                        self.macro_number(*surface_mm)?
                    )
                }
                ProbeFeature::OutsideCorner { corner_mm, .. } => {
                    let value = *corner_mm
                        .get(axis)
                        .ok_or("an outside corner is touched in X or Y")?;
                    format!("G65 P9811 {}{}", d.axes[axis], self.macro_number(value)?)
                }
                ProbeFeature::InsideCorner { corner_mm, .. } => format!(
                    "G65 P9815 {}{} {}{}",
                    d.axes[0],
                    self.macro_number(corner_mm[0])?,
                    d.axes[1],
                    self.macro_number(corner_mm[1])?
                ),
                ProbeFeature::Bore { diameter_mm, .. } => {
                    format!("G65 P9814 D{}", self.macro_number(*diameter_mm)?)
                }
                ProbeFeature::Pocket {
                    axis: a, width_mm, ..
                } => {
                    let a = match a {
                        crate::probe::Axis::X => 0,
                        crate::probe::Axis::Y => 1,
                        crate::probe::Axis::Z => {
                            return Err("an Inspection Plus pocket is measured in X or Y".into());
                        }
                    };
                    format!("G65 P9812 {}{}", d.axes[a], self.macro_number(*width_mm)?)
                }
                _ => unreachable!("refused above"),
            };
            out.push(format!("{call} {tail}"));
            pos = group[group.len() - 1].end;
            i += 3 * calls;
        }
        if d.probe_switching {
            out.push("G65 P9833".to_string());
        }
        Ok(out)
    }

    fn on_begin(&mut self, tolerance_mm: f64) -> Result<(), String> {
        if let Some(Controller::Carvera(_)) = &self.machine.controller {
            self.geometry_tolerance_mm = tolerance_mm;
            for code in ["G21", "G90", "G17", "G94", "M5", "M9"] {
                self.emit(&[code])?;
            }
            return Ok(());
        }
        match &self.machine.controller {
            Some(Controller::HaasNGC(h)) => {
                let number = h.program_number;
                self.emit(&["%"])?;
                self.emit(&[&format!("O{number}")])?;
            }
            None | Some(Controller::Carvera(_)) => {}
        }
        self.geometry_tolerance_mm = tolerance_mm;
        let d = self.machine.dialect.clone();
        for optional in ["language_native", "compression_off"] {
            if d.declares(optional) {
                self.emit(&[d.code(optional)?])?;
            }
        }
        let mode = if d.x_diameter {
            "lathe_diameter_mode"
        } else {
            "lathe_radius_mode"
        };
        if d.declares(mode) {
            self.emit(&[d.code(mode)?])?;
        }
        // The machine's first plane (G18 on a lathe).
        let plane = if self.machine.planes.contains(&crate::motion::Plane::Xy) {
            "plane_xy".to_string()
        } else {
            let first = self
                .machine
                .planes
                .first()
                .ok_or("machine declares no plane")?;
            format!("plane_{}", super::decode::plane_name(*first))
        };
        let units = if self.machine.output_units == "mm" {
            "units_mm"
        } else {
            "units_inch"
        };
        for effect in [
            units,
            "absolute",
            "center_incremental",
            plane.as_str(),
            "feed_per_minute",
            "rpm_mode",
            "radius_off",
            "length_off",
            "cycles_off",
            "frame_reset",
            "exact_stop",
            "spindle_off",
            "coolant_off",
        ] {
            if !d.fixed(effect) {
                self.emit(&[d.code(effect)?])?;
            }
        }
        match &self.machine.controller {
            Some(Controller::HaasNGC(h)) => {
                let rotation_scaling = h.rotation_scaling;
                self.lines.retain(|line| line != "G61");
                for line in &mut self.lines {
                    if line == "G52" {
                        *line = "G52 X0 Y0 Z0".into();
                    }
                }
                if rotation_scaling {
                    self.emit(&["G50"])?;
                    self.emit(&["G69"])?;
                }
                self.emit(&["G100 X0 Y0 Z0"])?;
                self.emit(&["G187"])?;
                self.emit(&["G61"])?;
            }
            None | Some(Controller::Carvera(_)) => {}
        }
        self.spindle_on = false;
        self.beam_on = false;
        self.coolant_mode = Coolant::Off;
        Ok(())
    }

    fn on_cutter_compensation(&mut self, side: CompensationSide) -> Result<(), String> {
        let d = self.machine.dialect.clone();
        if side == CompensationSide::Off {
            if d.compensation_with_move {
                self.pending_compensation = Some(vec![d.code("radius_off")?.to_string()]);
            } else {
                self.emit(&[d.code("radius_off")?])?;
            }
            return Ok(());
        }
        let code = d
            .code(if side == CompensationSide::Left {
                "radius_left"
            } else {
                "radius_right"
            })?
            .to_string();
        let words = if !d.compensation_register {
            vec![code]
        } else {
            if !d.compensation_word_free() {
                return Err(format!(
                    "this dialect uses {} for another word: it cannot write cutter compensation registers",
                    d.compensation_word
                ));
            }
            let register = self
                .tool_setting
                .as_ref()
                .and_then(|t| t.diameter_register)
                .ok_or("cutter compensation needs the tool's D register: declare ToolSetting(diameter_register=...) holding its wear")?;
            vec![code, format!("{}{register}", d.compensation_word)]
        };
        // With the move: written by on_motion in the next (straight XY) block.
        if d.compensation_with_move {
            self.pending_compensation = Some(words);
            Ok(())
        } else {
            self.emit_owned(words)
        }
    }

    /// Canned cycles (G73-G89, G84/G74) drill along the plane's normal: in
    /// G18 LinuxCNC drills along Y ("performed with respect to the
    /// currently-selected plane", LinuxCNC G-code reference, Canned Cycles).
    /// camlib's cycles drill along Z, so G17 is selected first (#183).
    fn cycle_plane(&mut self) -> Result<(), String> {
        use crate::motion::Plane;
        if self.machine.planes.contains(&Plane::Xy) {
            self.select_plane(Plane::Xy)?;
        }
        Ok(())
    }

    fn on_cycle(&mut self, event: &Event) -> Result<(), String> {
        let Event::Cycle {
            cycle,
            center_mm,
            z_mm,
            r_mm,
            initial_z_mm,
            return_to_r,
            feed_mm_min,
            peck_mm,
            dwell_s,
            reentry_mm,
            lift_mm,
            shift_mm,
            covers,
        } = event
        else {
            unreachable!()
        };
        match &self.machine.controller {
            Some(Controller::HaasNGC(h)) => {
                if matches!(cycle, DrillCycle::Peck | DrillCycle::ChipBreak) {
                    let code = if *cycle == DrillCycle::Peck {
                        "G83"
                    } else {
                        "G73"
                    };
                    let Some(setting) = h.setting_22_mm else {
                        return Err(format!(
                            "Haas {code} needs Setting 22 (Can Cycle Delta Z): declare setting_22_mm with the installed value"
                        ));
                    };
                    if *cycle == DrillCycle::Peck {
                        let Some(s52) = h.setting_52_mm else {
                            return Err("Haas G83 needs Setting 52 (G83 Retract Above R): declare setting_52_mm".into());
                        };
                        if s52 != 0. {
                            return Err(format!(
                                "Haas G83 with Setting 52 = {s52} mm clears chips above R, which camlib does not model: set Setting 52 to 0 (setting_52_mm=0) or drill without canned_cycle"
                            ));
                        }
                    }
                    let (source, name) = if *cycle == DrillCycle::Peck {
                        (*reentry_mm, "reentry_clearance_mm")
                    } else {
                        (*lift_mm, "chip_break_lift_mm")
                    };
                    let source = source.ok_or_else(|| format!("Haas {code} requires the operation {name}: declare its return distance in mm"))?;
                    if (source - setting).abs() > 1e-9 {
                        return Err(format!(
                            "the operation {name} {} mm differs from Setting 22 (Can Cycle Delta Z) {setting} mm: set {name}={setting}",
                            source
                        ));
                    }
                }
            }
            None | Some(Controller::Carvera(_)) => {}
        }
        let d = self.machine.dialect.clone();
        let effect = cycle_effect(*cycle);
        if self.feed_rev.is_some_and(|f| f != 0.) {
            return Err(
                "canned cycles are written with feeds per minute: return to G94 first".into(),
            );
        }
        // A cycle needs its own code, G98 return and G80 cancel.
        let return_effect = if *return_to_r {
            "cycle_return_r"
        } else {
            "cycle_return_initial"
        };
        if !(d.declares(effect) && d.declares(return_effect) && d.declares("cycles_off")) {
            return Ok(());
        }
        for (kind, source, machine, name) in [
            (
                DrillCycle::Peck,
                *reentry_mm,
                d.peck_reentry_mm,
                "reentry_clearance_mm",
            ),
            (
                DrillCycle::ChipBreak,
                *lift_mm,
                d.chip_break_lift_mm,
                "chip_break_lift_mm",
            ),
        ] {
            if *cycle == kind {
                let (Some(source), Some(machine)) = (source, machine) else {
                    return Err(format!(
                        "the operation {name} is missing for this pecking cycle"
                    ));
                };
                if (source - machine).abs() > 1e-9 {
                    return Err(format!(
                        "the operation {name} {source} mm differs from this controller's {} return amount {machine} mm: set {name}={machine}",
                        d.code(effect)?
                    ));
                }
            }
        }
        self.cycle_plane()?;
        if !return_to_r && self.cycle_open && self.cycle_initial != Some(*initial_z_mm) {
            // FANUC keeps the initial level from where the cycle mode began.
            self.emit(&[d.code("cycles_off")?])?;
            self.cycle_open = false;
        }
        if !self.cycle_open {
            self.cycle_initial = Some(*initial_z_mm);
        }
        if let Some(word) = self.modal("cycle_return", d.code(return_effect)?) {
            self.emit(&[&word])?;
        }
        let addresses = [
            d.axes[0].as_str(),
            d.axes[1].as_str(),
            d.axes[2].as_str(),
            "R",
        ];
        let mut words = self.words(
            &addresses,
            &[center_mm[0], center_mm[1], *z_mm, *r_mm],
            true,
        )?;
        for q in [peck_mm, shift_mm].into_iter().flatten() {
            let q = self.word("Q", *q, true)?;
            // Always with a decimal point: no control reads it as an increment count.
            words.push(if q.contains('.') { q } else { q + "." });
        }
        if let Some(s) = dwell_s {
            words.push(format!(
                "P{}",
                self.dwell_value(*s, d.cycle_dwell_unit == "ms")?
            ));
        }
        words.extend(self.words(&[d.feed_word.as_str()], &[*feed_mm_min], true)?);
        let mut all = vec![d.code(effect)?.to_string()];
        all.extend(words);
        self.emit_owned(all)?;
        self.cycle_open = true;
        self.covered = *covers;
        Ok(())
    }

    /// Round up to the first controller tick whose written duration covers
    /// the request. Compare the actual decimal word at both range boundaries.
    fn dwell_value(&self, seconds: f64, milliseconds: bool) -> Result<String, String> {
        let d = &self.machine.dialect;
        let prefix = self
            .operation
            .as_deref()
            .map_or(String::new(), |op| format!("{op}: "));
        let Some(max_s) = d.dwell_max_s else {
            return Err(format!(
                "{prefix}dwell {seconds} s cannot be written: the dialect declares no dwell range (GCodeDialect.dwell_max_s); declare the controller's longest dwell, from its manual, as GCodeDialect.dwell_max_s (camlib assumes none for any controller)"
            ));
        };
        let step = if milliseconds {
            0.001
        } else {
            d.dwell_resolution_s
        };
        let outside = || {
            format!(
                "{prefix}dwell {seconds} s is outside the controller range {step}..{max_s} s (GCodeDialect.dwell_resolution_s, GCodeDialect.dwell_max_s)"
            )
        };
        if !seconds.is_finite() || seconds <= 0. || seconds > max_s {
            return Err(outside());
        }
        let mut ticks = (seconds / step).floor() as u64;
        // Division can round across an integer tick at the precision limit.
        // Compare seconds as the decoder reads them, including at exact ticks.
        while ticks > 1 && dwell_seconds_text(step, ticks - 1).parse::<f64>().unwrap() >= seconds {
            ticks -= 1;
        }
        loop {
            let text = dwell_seconds_text(step, ticks);
            let written: f64 = text.parse().unwrap();
            if written > max_s || ticks > 1 << 53 {
                return Err(outside());
            }
            if written >= seconds {
                return Ok(if milliseconds {
                    ticks.to_string()
                } else {
                    text
                });
            }
            ticks += 1;
        }
    }

    fn on_motion(&mut self, motion: &Motion) -> Result<(), String> {
        if motion.kind.is_probe() {
            // The program validator keeps probing moves inside their cycle,
            // whose blocks carry them.
            return Err("a probing move outside its probing cycle".into());
        }
        let d = self.machine.dialect.clone();
        let c = &motion.curve;
        if motion.kind == MoveKind::Tap {
            return self.tap(motion);
        }
        if motion.kind == MoveKind::Thread {
            // The lead (feed per spindle revolution), not a feed.
            if !d.declares("thread_synchronized") {
                return Err(
                    "this dialect declares no spindle-synchronized threading (thread_synchronized)"
                        .into(),
                );
            }
            let rpm = self.rpm;
            if rpm == 0. || !matches!(c, Curve::Line { .. }) {
                return Err("threading needs a running spindle and a straight move".into());
            }
            let end = c.end();
            let feed = motion
                .feed_mm_min
                .ok_or("threading needs its synchronized feed")?;
            let mut all = vec![d.code("thread_synchronized")?.to_string()];
            all.extend(self.words(&[&d.axes[0], &d.axes[2]], &[end[0], end[2]], true)?);
            // The lead as written must be the thread's within the feed
            // tolerance (#469: a 2 mm lead at 4 decimals in inches is
            // F0.0787, 1.99898 mm, and was refused only when the program
            // was read back, as a motion that "differs").
            // A control may read the lead finer than its axis words
            // (`Machine::thread_lead_decimals`: FANUC's G32 F to 6 inch
            // decimals at IS-B).
            let lead = feed / rpm;
            let m = &self.machine;
            let decimals = m.thread_lead_decimals.unwrap_or(m.decimals);
            let word = self.words_at(&[&d.thread_lead_word], &[lead], true, decimals)?;
            let written: f64 = word[0][d.thread_lead_word.len()..]
                .parse::<f64>()
                .map_err(|e| e.to_string())?
                * m.unit();
            if (written - lead).abs() > m.feed_tolerance_mm_min / rpm {
                return Err(format!(
                    "thread lead {} mm is written {}: not within the feed tolerance at {rpm} rpm; the lead word is written at {decimals} decimals ({}): the nearest is {} mm, a thread of another lead. If the control reads the lead to more decimals than that, declare them (Machine.thread_lead_decimals, from the control's manual)",
                    (lead * 1e9).round() / 1e9,
                    word[0],
                    m.output_units,
                    (written * 1e9).round() / 1e9
                ));
            }
            all.extend(word);
            return self.emit_owned(all);
        }
        let circular = match c {
            Curve::Arc {
                plane, sweep_rad, ..
            }
            | Curve::Helix {
                plane, sweep_rad, ..
            } => Some((*plane, *sweep_rad, matches!(c, Curve::Helix { .. }))),
            Curve::Line { .. } => None,
        };
        match (&self.machine.controller, circular) {
            (None, _)
            | (Some(Controller::HaasNGC(_)), None)
            | (Some(Controller::Carvera(_)), _) => {}
            (Some(Controller::HaasNGC(_)), Some((plane, sweep, helix))) => {
                if plane != crate::motion::Plane::Xy {
                    return Err("native Haas reference arc requires G17".into());
                }
                let feed = motion
                    .feed_mm_min
                    .ok_or("Haas circular motion requires positive explicit feed")?;
                self.select_plane(crate::motion::Plane::Xy)?;
                let (end, offsets) = self.circular_values(c)?;
                let full = c.start()[..2] == c.end()[..2];
                let mut addresses = Vec::new();
                let mut values = Vec::new();
                if !full {
                    addresses.extend(["X", "Y"]);
                    values.extend([end[0], end[1]]);
                }
                if helix {
                    addresses.push("Z");
                    values.push(end[2]);
                }
                addresses.extend(["I", "J", "F"]);
                values.extend([offsets[0], offsets[1], feed]);
                let mut words = vec![if sweep > 0. { "G3".into() } else { "G2".into() }];
                words.extend(self.words(&addresses, &values, true)?);
                return self.emit_owned(words);
            }
        }
        let effect = if let Some((plane, sweep, _)) = circular {
            self.select_plane(plane)?;
            if sweep > 0. { "arc_ccw" } else { "arc_cw" }
        } else if motion.kind.is_rapid() && motion.feed_mm_min.is_none() {
            "rapid"
        } else {
            "linear"
        };
        let mut axes: Vec<usize> = vec![0, 1, 2];
        if d.x_diameter
            || d.tool_change == "lathe_t"
            || d.declares("lathe_diameter_mode")
            || d.declares("lathe_radius_mode")
        {
            // A lathe has no Y axis: its program has no Y words (LinuxCNC's
            // lathe programs, like FANUC's and Centroid's, are written in X
            // and Z).
            if c.start()[1] != 0. || c.end()[1] != 0. {
                return Err("a lathe has no Y axis: every move stays at y = 0".into());
            }
            if circular.is_some_and(|(plane, _, _)| plane != crate::motion::Plane::Xz) {
                return Err("a lathe has no Y axis: its arcs are in the XZ plane (G18)".into());
            }
            axes = vec![0, 2];
        }
        if let Some((plane, _, helix)) = circular
            && !helix
        {
            let normal = plane.axes()[2];
            axes.retain(|i| *i != normal);
        }
        let mut addresses: Vec<String> = axes.iter().map(|i| d.axes[*i].clone()).collect();
        let end = c.end();
        let mut values: Vec<f64> = axes.iter().map(|i| end[*i]).collect();
        // Vertical in the plan: this motion, or the source it was lowered from.
        let start = c.start();
        let source_vertical = matches!(
            &self.source_event,
            Some(Event::Motion { motion: Motion { curve: Curve::Line { start, end }, .. } })
                if start[0] == end[0] && start[1] == end[1]
        );
        let vertical = (start[0] == end[0] && start[1] == end[1]) || source_vertical;
        if circular.is_none()
            && let Some(position) = self.position_mm
            && vertical
            && (position[0] - end[0]).hypot(position[1] - end[1])
                + 0.5 * self.machine.unit() * 10f64.powi(-(self.machine.decimals as i32))
                <= self.machine.tolerance_mm
        {
            // A straight vertical move keeps the controller's current XY (an
            // arc's representable end may differ by a few words) whenever the
            // block stays within the tolerance of the source: its XY offset
            // plus half a word of Z rounding. Writing the source XY would add
            // a sideways step to a move leaving the surface it touches.
            values = axes
                .iter()
                .map(|i| if *i < 2 { position[*i] } else { end[*i] })
                .collect();
        }
        if circular.is_none()
            && let Some(position) = self.position_mm
            && self.placed.iter().any(|p| *p)
            && self.pending_compensation.as_ref().is_none_or(Vec::is_empty)
        {
            // An axis the controller placed itself (the start pose, a tool
            // change's machine position) that this move keeps gets no word:
            // a word, even of the same value, commands the axis to that work
            // position through the controller's actual work offset, so it
            // would move by the offset's error (at a travel limit, beyond
            // it). The decoders read an absent word as the current position.
            // A block left with no axis word is no move: it is written whole,
            // as a bare G0 is no motion block to the decoders.
            let kept: Vec<usize> = (0..axes.len())
                .filter(|&k| !(self.placed[axes[k]] && values[k] == position[axes[k]]))
                .collect();
            if !kept.is_empty() {
                addresses = kept.iter().map(|&k| addresses[k].clone()).collect();
                values = kept.iter().map(|&k| values[k]).collect();
            }
        }
        if let Some((plane, _, _)) = circular {
            let [u, v, _] = plane.axes();
            addresses.push(d.centers[u].clone());
            addresses.push(d.centers[v].clone());
            let (e, offsets) = self.circular_values(c)?;
            values = axes.iter().map(|i| e[*i]).collect();
            values.extend([offsets[u], offsets[v]]);
        }
        if let Some(feed) = motion.feed_mm_min {
            let per_rev = self.feed_rev.filter(|f| *f != 0.);
            if per_rev.is_some() && motion.kind.is_rapid() {
                return Err(
                    "a programmed traverse feed cannot be written in feed per revolution mode"
                        .into(),
                );
            }
            addresses.push(d.feed_word.clone());
            values.push(per_rev.unwrap_or(feed));
        }
        let carried = self.pending_compensation.take().unwrap_or_default();
        if !carried.is_empty() && (circular.is_some() || !["rapid", "linear"].contains(&effect)) {
            return Err("cutter compensation turns on/off over a straight G0/G1 move".into());
        }
        let refs: Vec<&str> = addresses.iter().map(String::as_str).collect();
        let mut all = vec![d.code(effect)?.to_string()];
        all.extend(carried);
        all.extend(self.words(&refs, &values, true)?);
        self.emit_owned(all)
    }

    /// A tapping pair: the downward motion is the whole cycle; the return is
    /// part of it (G33.1 returns by itself; G84 needs G80 afterwards).
    fn tap(&mut self, motion: &Motion) -> Result<(), String> {
        let d = self.machine.dialect.clone();
        let (start, end) = (motion.curve.start(), motion.curve.end());
        if self.feed_rev.is_some_and(|f| f != 0.) || self.css {
            return Err(
                "tapping is written at a fixed rpm with feeds per minute (G97, G94)".into(),
            );
        }
        let left = match self.spindle_direction {
            Some(SpindleDirection::Ccw) => true,
            Some(SpindleDirection::Cw) => false,
            None => {
                return Err(
                    "tapping needs the running spindle direction (the thread hand) known to the post".into(),
                );
            }
        };
        let cycle = if left { "tap_cycle_left" } else { "tap_cycle" };
        if end[2] > start[2] {
            if d.declares(cycle) {
                self.emit(&[d.code("cycles_off")?])?;
            } else if d.parentheses_comments {
                self.comment("G33.1 returns to the start")?;
            } else {
                return Err(
                    "tapping return needs a block: declare tap_cycle (G84/G80) or comments".into(),
                );
            }
            return Ok(());
        }
        let rpm = self.rpm;
        if rpm == 0. {
            return Err("tapping needs the spindle running".into());
        }
        if !d.declares("tap_synchronized") && d.declares(cycle) {
            self.cycle_plane()?;
        }
        let feed = motion
            .feed_mm_min
            .ok_or("tapping needs its synchronized feed")?;
        let scale = self.machine.unit();
        if d.declares("tap_synchronized") {
            // Pitch per spindle revolution.
            let pitch = feed / rpm / scale;
            let k = format!("{pitch:.6}");
            let z = self.word(&d.axes[2], end[2], true)?;
            self.emit(&[
                d.code("tap_synchronized")?,
                &z,
                &format!("K{}", rstrip(rstrip(&k, '0'), '.')),
            ])
        } else if d.declares(cycle) && d.tap_pitch_word.is_some() {
            // Lead per spindle revolution, always with a decimal point.
            let lead = format!("{:.6}", feed / rpm / scale);
            let mut all = vec![d.code(cycle)?.to_string()];
            all.extend(self.words(
                &[&d.axes[0], &d.axes[1], &d.axes[2], "R"],
                &[end[0], end[1], end[2], start[2]],
                true,
            )?);
            all.push(format!(
                "{}{}",
                d.tap_pitch_word.as_deref().unwrap(),
                rstrip(&lead, '0')
            ));
            self.emit_owned(all)
        } else if d.declares(cycle) {
            let mut all = vec![d.code(cycle)?.to_string()];
            all.extend(self.words(
                &[&d.axes[0], &d.axes[1], &d.axes[2], "R", &d.feed_word],
                &[end[0], end[1], end[2], start[2], feed],
                true,
            )?);
            self.emit_owned(all)
        } else if left {
            Err("this machine dialect declares no left-hand tapping (tap_synchronized G33.1, or tap_cycle_left such as G74): a left-hand tap cannot be written for it".into())
        } else {
            Err(
                "this machine dialect declares no tapping cycle (tap_synchronized or tap_cycle)"
                    .into(),
            )
        }
    }

    /// Representable endpoint and incremental centre offsets in mm.
    fn circular_values(&self, curve: &Curve) -> Result<(Vec3, Vec3), String> {
        let position = self
            .position_mm
            .ok_or("arc without a decoded start position")?;
        let m = &self.machine;
        let tolerance = self
            .setup_tolerance_mm
            .map_or(m.tolerance_mm, |s| m.tolerance_mm.min(s));
        crate::post_rounding::circular_words(
            curve,
            position,
            m.unit(),
            m.decimals as usize,
            self.geometry_tolerance_mm,
            tolerance,
            crate::post_rounding::RadiusTolerance {
                absolute_mm: m.dialect.radius_tolerance_mm,
                relative: m.dialect.radius_relative_tolerance,
                written_mm: m.dialect.arc_word_mismatch_mm,
            },
            m.max_sweep_rad,
        )
        .map_err(|error| {
            if let Some(setup) = self.setup_tolerance_mm
                && setup < m.tolerance_mm
            {
                format!(
                    "{error}. Arc {:?} -> {:?} cannot be written as G2/G3 within the setup's tolerance_mm ({} mm) at {} decimals ({}). Use lowering with native_arcs=true to emit checked line segments for only such arcs, a machine with decimals {} if the controller accepts that precision, or a larger setup tolerance_mm.",
                    curve.start(),
                    curve.end(),
                    format_g(setup),
                    m.decimals,
                    m.output_units,
                    m.decimals + 1
                )
            } else {
                format!(
                    "{error}. Arc {:?} -> {:?} cannot be written as G2/G3 at {} decimals ({}). Use lowering with native_arcs=true to emit checked line segments for only such arcs, or a machine with decimals {} if the controller accepts that precision.",
                    curve.start(),
                    curve.end(),
                    m.decimals,
                    m.output_units,
                    m.decimals + 1
                )
            }
        })
    }

    /// Whether `circular_values` finds exact words for an arc from the
    /// current position (the lowering decision for native arcs).
    pub(crate) fn writes_arc(&self, curve: &Curve) -> bool {
        self.circular_values(curve).is_ok()
    }

    fn on_finish(&mut self) -> Result<(), String> {
        if let Some(Controller::Carvera(_)) = &self.machine.controller {
            if self.spindle_on {
                self.emit(&["M5"])?;
            }
            if self.coolant_mode != Coolant::Off {
                self.emit(&["M9"])?;
            }
            self.emit(&["G53 G0 Z-3"])?;
            return self.emit(&["M30"]);
        }
        let d = self.machine.dialect.clone();
        for effect in ["spindle_off", "coolant_off", "length_off", "end"] {
            // Omit a stop only when this post knows the state is already off.
            if effect == "spindle_off" && !self.spindle_on {
                continue;
            }
            if effect == "coolant_off" && self.coolant_mode == Coolant::Off {
                continue;
            }
            self.emit(&[d.code(effect)?])?;
        }
        match &self.machine.controller {
            Some(Controller::HaasNGC(_)) => {
                self.emit(&["%"])?;
            }
            None | Some(Controller::Carvera(_)) => {}
        }
        Ok(())
    }
}
