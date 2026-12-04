"""GRBL 1.1h post: one preloaded tool, straight lines, GRBL's own arithmetic.

Reference: GRBL 1.1h source (gcode.c for the accepted words and modes,
nuts_bolts.c read_float for number reading, config.h LINE_BUFFER_SIZE 80) and
its laser-mode documentation ($30 maximum spindle speed, $32 laser mode).

Program shape:

    G21 (G20), G90, G91.1, G17, G94, G40, G49, G80, G92.1, G61, M5, M9
    G54                     G54..G59 only
    T<n>                    the tool number only: no tool changer, no H offsets
    S<rpm> M3               or, in laser mode, S<power> M4
    G1 [F] M3, G4 P, M4     laser mode: a pierce delay, the beam on at rest
    G0/G1 X Y Z [F]         lines only: arcs are posted as checked segments
    M5, M9, G49, M2

Premises (declared, not checked on the machine):
- One tool, loaded and touched off before the program: its length is part of
  the work offset (no G43). ``work_offset_machine_mm`` is that offset in
  machine coordinates and ``initial_machine_mm`` the machine position at the
  start; their binary32 difference is the decoded start.
- GRBL reads every number with its own eight-digit decimal routine and keeps
  positions as binary32 machine coordinates. The decoder reproduces exactly
  that arithmetic (camlib's native GRBL model), so a posted program is checked
  where GRBL will actually move.
- Lines are at most 79 characters (LINE_BUFFER_SIZE 80); numbers use at most
  eight digits, so precision drops for large values.
- GRBL ignores M1: optional stops are refused.
- Laser mode ($32=1): the beam is on with M4 S<power>, scaled by
  ``beam_s_max`` = $30.
- A dwell with the beam fired (ThermalCut's ``pierce_delay_s``) is written
  at constant power: ``G1 [F] M3``, ``G4 P<s>``, ``M4``. Under M4 the beam
  is off while the machine stands still ("When not in motion, M4 dynamic
  mode turns off the laser"), M3 "keeps the laser power as programmed,
  regardless if the machine is moving, accelerating, or stopped", and
  "The laser will only turn on when Grbl is in a G1, G2, or G3 motion
  mode": after the rapid to the pierce point the program is in G0, so the
  M3 block states G1 (Grbl v1.1 Laser Mode, doc/markdown/laser_mode.md,
  "Laser Mode Operation"; Grbl 1.1h source, gnea/grbl bfb67f0, gcode.c
  gc_execute_line, the laser-mode block
  before step 0 and steps 4 and 7; spindle_control.c spindle_set_state).
  A G1 needs a feed (gcode.c step 20, STATUS_GCODE_UNDEFINED_FEED_RATE):
  until the program has stated one, that block carries F at the machine's
  declared maximum feed. No move is made at it: every G1 move states its
  own F. The decoder follows the same three states (M3 or M4, G0 or G1,
  a feed stated) and refuses a dwell read with the beam off.
- Marking (``ThermalMark``) only on a machine declared with
  ``beam_mark="power"``: GRBL has no marking process, a mark is the same
  M4 S<power> at the marking power (Grbl v1.1 Laser Mode: S sets the laser
  power; M4 dynamic power is "very useful for clean, precise engraving").
  The marking power, feed and height are the caller's.
No controller connection; verify on the machine before cutting.
"""

from dataclasses import dataclass, replace
import math

from camlib._buffers import native
from camlib.motion import Beam, BeamMark, Line, Motion
from camlib.post import Machine, GCodeDialect, GCodePost
from camlib.postprocessor import GCodeDecoder, _WORD, _kind

_REFERENCE = "GRBL 1.1h (gcode.c, nuts_bolts.c read_float, config.h)"
_LINE_LIMIT = 79


def _dialect(beam_s_max=None, beam_mark=None, dwell_max_s=None):
    commands = (
        GCodeDialect()
        .with_commands(
            rpm_mode=None,
            exact_stop="G61",
            length_on=None,
            tool_change=None,
            optional_stop=None,
            radius_left=None,
            radius_right=None,
            drill_cycle=None,
            drill_dwell_cycle=None,
            peck_cycle=None,
            chip_break_cycle=None,
            cycle_return_initial=None,
            bore_cycle=None,
            bore_dwell_cycle=None,
            bore_stop_cycle=None,
            tap_synchronized=None,
        )
        .commands
    )
    return replace(
        GCodeDialect(),
        commands=commands,
        # GRBL has no G97: rpm mode is its only spindle mode.
        fixed_modes=("rpm_mode",),
        tool_change="direct_t",
        beam_effect="spindle_ccw",
        beam_s_max=beam_s_max,
        beam_mark=beam_mark,
        radius_tolerance_mm=0,
        dwell_max_s=dwell_max_s,
    )


@dataclass(frozen=True, kw_only=True)
class GrblMachine(Machine):
    """A GRBL machine: the controller facts are fixed here, the machine's own
    (units, precision, limits, coolant) come from the caller."""

    work_offset_machine_mm: tuple
    initial_machine_mm: tuple
    reference: str = _REFERENCE

    def __post_init__(self):
        super().__post_init__()
        if self.dialect.beam_mark not in (None, "power"):
            raise ValueError('GRBL has no marking process: a laser marks by its power word (beam_mark="power")')
        if self.dialect != _dialect(self.dialect.beam_s_max, self.dialect.beam_mark, self.dialect.dwell_max_s):
            raise ValueError("dialect differs from the GRBL 1.1h subset")
        if (
            len(self.tools) != 1
            or not 1 <= self.tools[0].number <= 255
            or self.tools[0].length_register != 1
            or self.arcs
            or self.helices
            or self.tool_changes
            or self.tool_change_position_mode != "preserve_tip"
        ):
            raise ValueError(
                "GRBL: one preloaded tool (T1..255, length slot 1), lines only, no tool changes, the tip stays put"
            )
        for value in (*self.work_offset_machine_mm, *self.initial_machine_mm):
            if not (math.isfinite(value) and abs(value) <= 1e6) or len(self.work_offset_machine_mm) != 3:
                raise ValueError("GRBL needs finite three-axis work offset and initial machine positions")


def define_machine(
    name,
    tool,
    *,
    work_offset_machine_mm,
    initial_machine_mm,
    beam_s_max=None,
    beam_mark=None,
    dwell_max_s=None,
    **machine,
):
    """``tool``: the preloaded tool's ToolSetting (its position_after_mm is the
    program's initial position). ``machine``: units, precision, limits and
    coolant of this machine (camlib assumes none of them). ``beam_mark="power"``
    declares that this laser marks (``ThermalMark``) with its power word."""
    if beam_mark not in (None, "power"):
        raise ValueError('GRBL has no marking process: a laser marks by its power word (beam_mark="power")')
    return GrblMachine(
        name,
        (tool,),
        dialect=_dialect(beam_s_max, beam_mark, dwell_max_s),
        planes=("xy",),
        arcs=False,
        helices=False,
        max_sweep_rad=math.tau,
        tool_changes=False,
        max_tool_number=255,
        max_length_register=1,
        tool_change_position_mode="preserve_tip",
        work_offset_machine_mm=tuple(work_offset_machine_mm),
        initial_machine_mm=tuple(initial_machine_mm),
        **machine,
    )


class GrblPost(GCodePost):
    version = "grbl-1.1h-2"

    def number(self, value, *, dimensional=True):
        # GRBL reads at most eight digits of a number: drop decimals until the
        # written value fits, so what it reads is what was written.
        if not math.isfinite(value) or abs(value) > 1e6:
            raise ValueError("invalid post number")
        value = value / (25.4 if dimensional and self.machine.output_units == "inch" else 1)
        for places in range(self.machine.decimals, -1, -1):
            text = f"{value:.{places}f}".rstrip("0").rstrip(".")
            text = "0" if text in ("", "-0") else text
            if sum(c.isdigit() for c in text) <= 8:
                return text
        raise ValueError("GRBL eight-digit numeric budget exceeded")

    def emit(self, *words):
        super().emit(*words)
        if len(self._lines[-1]) > _LINE_LIMIT:
            raise ValueError(f"GRBL lines are at most {_LINE_LIMIT} characters")

    def on_dwell(self, event):
        if not getattr(self, "_beam_on", False):
            return super().on_dwell(event)
        # The beam is fired (M4): hold it on for the dwell at constant power
        # (M3) in the G1 state, then return to M4 for the cut. See the
        # module documentation for the GRBL source this follows.
        d = self.machine.dialect
        feed = ()
        if not getattr(self, "_feed_stated", False):
            feed = (self.word(d.feed_word, self.machine.max_feed_mm_min),)
            self._feed_stated = True
        self.emit(d.code("linear"), *feed, d.code("spindle_cw"))
        self.emit(d.code("dwell"), d.dwell_word + self._dwell_value(event.seconds, milliseconds=False))
        self.emit(d.code(d.beam_effect))

    def on_motion(self, motion):
        if not (motion.kind in ("rapid", "shift") and motion.feed_mm_min is None):
            # Every fed move is written with its F: GRBL holds a feed from here on.
            self._feed_stated = True
        # A move vertical in the plan is written with Z only: GRBL keeps the
        # X and Y it holds. Rewriting them could not reproduce its binary32
        # values (its 8-digit reader rounds again), so a retract could step
        # sideways off the surface it leaves.
        c = motion.curve
        source = getattr(getattr(self, "source_event", None), "curve", None)
        position = getattr(self, "position_mm", None)
        vertical = isinstance(c, Line) and (
            c.start[:2] == c.end[:2] or (isinstance(source, Line) and source.start[:2] == source.end[:2])
        )
        if (
            vertical
            and position is not None
            and all(abs(position[k] - c.end[k]) <= self.machine.tolerance_mm / 2 for k in (0, 1))
        ):
            d = self.machine.dialect
            rapid = motion.kind in ("rapid", "shift") and motion.feed_mm_min is None
            feed = () if rapid else (self.word(d.feed_word, motion.feed_mm_min),)
            self.emit(d.code("rapid" if rapid else "linear"), self.word(d.axes[2], c.end[2]), *feed)
            return
        super().on_motion(motion)

    def on_tool_change(self, event):
        # The preloaded tool: its number only (GRBL has no M6 or H offsets).
        self.emit(self.machine.dialect.tool_word + str(event.number))

    def on_stop(self, event):
        if event.optional:
            raise ValueError("GRBL ignores M1: optional stops are not supported")
        super().on_stop(event)


class GrblDecoder(GCodeDecoder):
    """Reads posted GRBL blocks with GRBL's own arithmetic."""

    version = "grbl-1.1h-binary32-2"

    # Laser mode as the blocks read so far leave GRBL (gcode.c
    # gc_execute_line): M3 constant power in effect (else M4 dynamic), the
    # motion mode of modal group 1 (None before the first G0/G1), and
    # whether the program has stated a feed.
    laser_constant = False
    motion_mode = None
    feed_stated = False

    def beam_on_at_rest(self):
        # The beam is on while GRBL stands still only under M3 (spindle_control.c
        # spindle_set_state: M4 in laser mode is set to zero power) and in a
        # G1/G2/G3 motion mode (gcode.c: any other mode sets
        # GC_PARSER_LASER_DISABLE, which passes zero power).
        return self.laser_constant and self.motion_mode == "linear"

    def __init__(self, machine, program):
        super().__init__(machine, program)
        start = tuple(
            native.grbl_start_mm(m, o) for m, o in zip(machine.initial_machine_mm, machine.work_offset_machine_mm)
        )
        if math.dist(start, program.initial_position_mm) > machine.tolerance_mm:
            raise ValueError("GRBL initial binary32 machine/work-offset pose disagrees with the program start")
        self.position = start

    def read_line(self, line, context=None):
        if len(line) > _LINE_LIMIT:
            raise ValueError(f"GRBL lines are at most {_LINE_LIMIT} characters")

        def grbl(match):
            word, number = match.group(1), match.group(2)
            if word.upper() in "GMN":
                return match.group(0)
            return word + repr(native.grbl_number(number))

        d = self.machine.dialect
        words = line.split(";", 1)[0].upper().split()
        linear = d.code("linear")
        if (
            words[:1] == [linear]
            and words[-1] == d.code("spindle_cw")
            and len(words) in (2, 3)
            and self.active is not None
            and not self.tool_pending
            and self.active.tool in self.beams
        ):
            # ``G1 [F] M3``: constant power, in the G1 state, moving nothing.
            if not self.rpm or self.laser_constant:
                raise ValueError("GRBL laser: constant power (M3) for a dwell is read only with the beam fired by M4")
            if len(words) == 3:
                if words[1][:1] != d.feed_word or not native.grbl_number(words[1][1:]) > 0:
                    raise ValueError("GRBL laser: the constant power block takes only a positive feed word")
            elif not self.feed_stated:
                raise ValueError("GRBL refuses a G1 before any feed is stated (error 22: undefined feed rate)")
            self.laser_constant, self.motion_mode, self.feed_stated = True, "linear", True
            return []
        if words == [d.code("spindle_ccw")] and self.laser_constant:
            # Back to dynamic power for the cut; S stays as it was stated.
            self.laser_constant = False
            return []
        output = super().read_line(_WORD.sub(grbl, line), context)
        if words[:1] == [d.code("rapid")]:
            self.motion_mode = "rapid"
        elif words[:1] == [linear]:
            self.motion_mode, self.feed_stated = "linear", True
        for event in output:
            if isinstance(event, (Beam, BeamMark)):
                self.laser_constant = False
            elif isinstance(event, Motion) and self.laser_constant:
                raise ValueError("GRBL laser: a move under constant power (M3); the cut runs under M4 as declared")
        if self.tool_pending and self.active is not None:
            # T selects the preloaded tool; its length is metadata slot 1.
            output.append(self._length(self.active.length_register))
        return output

    def _motion(self, effect, values, context):
        if effect not in ("rapid", "linear"):
            raise ValueError("GRBL is posted with lines only")
        d = self.machine.dialect
        self.validate_initialized()
        if context is None or self.active is None or self.length is None or self.offset is None or self.tool_pending:
            raise ValueError("NC motion with unknown attribution/tool/length/offset")
        used = set()
        start = self.position
        end = list(start)
        for i, axis in enumerate(d.axes):
            if axis in values:
                end[i] = native.grbl_axis_mm(values[axis], self.units, self.machine.work_offset_machine_mm[i])
                used.add(axis)
        end = tuple(end)
        feed = None
        if effect == "linear":
            used.add(d.feed_word)
            if values.get(d.feed_word, 0) <= 0:
                raise ValueError("NC motion needs positive explicit feed")
            feed = native.grbl_feed_mm_min(values[d.feed_word], self.units)
        if set(values) - used:
            raise ValueError("unused/unsupported NC words: " + str(sorted(set(values) - used)))
        motion = Motion(
            context["id"],
            context["operation"],
            self.active.tool,
            Line(start, end),
            feed,
            _kind(effect == "rapid", context["kind"]),
        )
        self.position = end
        return None if end == start else motion
