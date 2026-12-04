"""Ordinary Python machines, posts, and independently decoded nominal output.

No controller-name registry. A dialect declares command semantics; a post owns
formatting. Native code validates typed state and complete geometric trajectories.
This is a declared controller model, not external interpreter/machine qualification.
"""

from __future__ import annotations

from copy import copy, deepcopy
from dataclasses import asdict, dataclass, field, replace
from decimal import Decimal, localcontext
from itertools import islice
import math
import json
import re
import uuid
from types import MappingProxyType

from ._buffers import native
from .dynamics import MotionPolicy
from .motion import (
    Arc,
    Helix,
    Line,
    Motion,
    ToolChange,
    WorkOffset,
    Spindle,
    Coolant,
    Stop,
    Dwell,
    Cycle,
    CutterCompensation,
    SpindleOrient,
    Beam,
    BeamMark,
    BeamStart,
    HeightControl,
    SurfaceSpeed,
    FeedPerRev,
    Probe,
    WorkFrame,
)


@dataclass(frozen=True)
class Command:
    effect: str
    code: str


_DEFAULT_COMMANDS = tuple(
    Command(effect, code)
    for effect, code in (
        ('rapid', 'G0'),
        ('linear', 'G1'),
        ('arc_cw', 'G2'),
        ('arc_ccw', 'G3'),
        ('units_mm', 'G21'),
        ('units_inch', 'G20'),
        ('absolute', 'G90'),
        ('center_incremental', 'G91.1'),
        ('plane_xy', 'G17'),
        ('plane_xz', 'G18'),
        ('plane_yz', 'G19'),
        ('feed_per_minute', 'G94'),
        ('rpm_mode', 'G97'),
        ('radius_off', 'G40'),
        ('radius_left', 'G41'),
        ('radius_right', 'G42'),
        ('length_off', 'G49'),
        ('cycles_off', 'G80'),
        ('frame_reset', 'G92.1'),
        ('exact_stop', 'G61.1'),
        ('length_on', 'G43'),
        ('spindle_cw', 'M3'),
        ('spindle_ccw', 'M4'),
        ('spindle_off', 'M5'),
        ('tool_change', 'M6'),
        ('mist', 'M7'),
        ('flood', 'M8'),
        ('coolant_off', 'M9'),
        ('stop', 'M0'),
        ('optional_stop', 'M1'),
        ('end', 'M2'),
        # Dwell: G4 with the time in seconds in dwell_word (LinuxCNC, GRBL).
        ('dwell', 'G4'),
        # Canned drilling cycles (X Y Z R F; Q peck; P dwell), G98 return to the
        # initial level, cancelled by G80 (LinuxCNC interp_cycles.cc).
        ('drill_cycle', 'G81'),
        ('drill_dwell_cycle', 'G82'),
        ('peck_cycle', 'G83'),
        ('chip_break_cycle', 'G73'),
        ('cycle_return_initial', 'G98'),
        # Boring: feed out (G85), dwell and feed out (G89), spindle stop and
        # rapid out (G86, the spindle restarts in its direction).
        ('bore_cycle', 'G85'),
        ('bore_dwell_cycle', 'G89'),
        ('bore_stop_cycle', 'G86'),
        # LinuxCNC rigid tapping: G33.1 Z K(pitch) taps to Z, reverses the spindle
        # and returns to the start, synchronized to the spindle.
        ('tap_synchronized', 'G33.1'),
    )
)
# Canned tapping cycle (FANUC/Haas style G84 X Y Z R F, cancelled by G80).
# Declared per machine with with_commands(tap_cycle='G84', tap_synchronized=None).
# Left-hand canned tapping (FANUC/Haas G74, same words): declared per machine
# with tap_cycle_left='G74'. The spindle must already turn counterclockwise
# (M4) before G74 and clockwise (M3) before G84 (FANUC 0i-MB B-63844EN/02
# 13.1.2: "Before specifying G74, use ... M code to rotate the spindle
# counterclockwise"). LinuxCNC G33.1 reverses whatever direction is running
# (interp_convert.cc accepts M3 or M4; tp.c inverts the commanded speed), so
# M4 + G33.1 taps a left-hand thread.
# Oriented spindle stop (M19) and the fine boring cycle (G76 X Y Z R Q [P] F:
# feed to Z, dwell, oriented stop, shift Q away from the edge, rapid out,
# shift back, spindle CW) need the machine's orientation: declared per
# machine with oriented_edge_deg (LinuxCNC's G76 is a lathe threading cycle).
# Torch height control on/off (e.g. QtPlasmaC M63/M62 P2), with an optional
# word (height_control_word) written after the code.
# Lathe threading: a spindle-synchronized line (LinuxCNC G33 Z K<lead>,
# FANUC/Centroid G32 Z F<lead>), the lead in thread_lead_word.
# Beam marking with a controller process selection (beam_mark='mode'): the
# machine's own codes for its marking process and its cutting process
# (mark_mode, cut_mode), written with the beam off before the beam word.
# camlib knows no such code: the machine's owner declares both.
_CYCLE_EFFECTS = frozenset(
    (
        'tap_cycle',
        'cycle_return_r',
        'tap_cycle_left',
        'fine_bore_cycle',
        'spindle_orient',
        'height_control_on',
        'height_control_off',
        'thread_synchronized',
        'mark_mode',
        'cut_mode',
    )
)
# Lathe spindle and feed modes, declared per machine: constant surface
# speed (G96 S<m/min or ft/min>, its rpm limit as G50 S in its own block
# (css_limit) or a word in the G96 block (css_limit_word, LinuxCNC D)) and
# feed per revolution (G95; Centroid/FANUC lathes G99, with G98 per minute).
_LATHE_EFFECTS = frozenset(('css_on', 'css_limit', 'feed_per_rev'))
_GROUPS = {
    **dict.fromkeys(('cycle_return_initial', 'cycle_return_r'), 'cycle_return'),
    **dict.fromkeys(('css_on', 'rpm_mode'), 'speed_mode'),
    **dict.fromkeys(('feed_per_rev', 'feed_per_minute'), 'feed_mode'),
    **dict.fromkeys(
        (
            'rapid',
            'linear',
            'arc_cw',
            'arc_ccw',
            'tap_synchronized',
            'tap_cycle',
            'tap_cycle_left',
            'thread_synchronized',
            'drill_cycle',
            'drill_dwell_cycle',
            'peck_cycle',
            'chip_break_cycle',
            'bore_cycle',
            'bore_dwell_cycle',
            'bore_stop_cycle',
            'fine_bore_cycle',
        ),
        'motion',
    ),
    **dict.fromkeys(('units_mm', 'units_inch'), 'units'),
    **dict.fromkeys(('plane_xy', 'plane_xz', 'plane_yz'), 'plane'),
    **dict.fromkeys(('spindle_cw', 'spindle_ccw', 'spindle_off', 'spindle_orient'), 'spindle'),
    **dict.fromkeys(('flood', 'mist', 'coolant_off'), 'coolant'),
    **dict.fromkeys(('length_on', 'length_off'), 'length'),
    **dict.fromkeys(('radius_off', 'radius_left', 'radius_right'), 'radius'),
    **dict.fromkeys(('stop', 'optional_stop', 'end'), 'stop'),
    **dict.fromkeys(('height_control_on', 'height_control_off'), 'height_control'),
    **dict.fromkeys(('mark_mode', 'cut_mode'), 'beam_process'),
}
_REQUIRED = frozenset(
    (
        'units',
        'absolute',
        'center_incremental',
        'plane',
        'feed_per_minute',
        'rpm_mode',
        'radius_off',
        'length',
        'cycles_off',
        'frame_reset',
        'exact_stop',
        'spindle_off',
        'coolant_off',
    )
)
# Lathe X mode codes (LinuxCNC G7 diameter / G8 radius), written in the
# header when declared.
_OPTIONAL_EFFECTS = frozenset(('language_native', 'compression_off', 'lathe_diameter_mode', 'lathe_radius_mode'))
_NUMBER = re.compile(r'[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)')
_WORD = re.compile(r'([A-Za-z])\s*([+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+))')
_INVALID_BLOCK = re.compile(r'[^\t\x20-\x7e]')
_STATE_ONLY = (
    frozenset(
        (
            'units_mm',
            'units_inch',
            'absolute',
            'center_incremental',
            'plane_xy',
            'plane_xz',
            'plane_yz',
            'feed_per_minute',
            'rpm_mode',
            'radius_off',
            'length_off',
            'cycles_off',
            'frame_reset',
            'exact_stop',
            'cycle_return_initial',
            'cycle_return_r',
        )
    )
    | _OPTIONAL_EFFECTS
)
_DRILL_CYCLES = {
    'drill': 'drill_cycle',
    'dwell': 'drill_dwell_cycle',
    'peck': 'peck_cycle',
    'chip_break': 'chip_break_cycle',
    'bore': 'bore_cycle',
    'bore_dwell': 'bore_dwell_cycle',
    'bore_stop': 'bore_stop_cycle',
    'fine_bore': 'fine_bore_cycle',
}
_DWELL_CYCLES = frozenset(('drill_dwell_cycle', 'bore_dwell_cycle'))
_BORE_CYCLES = frozenset(('bore_cycle', 'bore_dwell_cycle', 'bore_stop_cycle', 'fine_bore_cycle'))

# The axes a tool change leaves where the controller placed them, by
# tool_change_position_mode: z_home sends Z to its home (LinuxCNC
# TOOL_CHANGE_QUILL_UP, Centroid CNC12 M6), table moves every axis to the
# tool-change pose (TOOL_CHANGE_POSITION, G30). A lathe's preserve_carriage
# moves no axis and puts every axis under the new tool's offset: each stands
# where the controller holds it, at a work position no block has commanded
# (#416). The other modes move no axis to a machine position.
_TOOL_CHANGE_PLACES = {'z_home': (2,), 'table': (0, 1, 2), 'preserve_carriage': (0, 1, 2)}


def _uncommented(line, parentheses):
    """The part of a block every decoder reads: before its first ';' and,
    when the dialect makes them comments, outside parentheses. None for
    unbalanced parentheses, which no decoder accepts."""
    body = line.split(';', 1)[0]
    if not parentheses:
        return body
    out, depth = [], 0
    for ch in body:
        if ch == '(':
            depth += 1
        elif ch == ')':
            if depth == 0:
                return None
            depth -= 1
        elif depth == 0:
            out.append(ch)
    return None if depth else ''.join(out)


def _axis_words(line, dialect):
    """The work axes a block may write: those whose address letter appears in
    it outside a comment, the rule of the machine check (``axis_words`` in
    src/machine/session.rs). Any other appearance of the letter counts too,
    which only writes more words. Unbalanced parentheses count every axis."""
    body = _uncommented(line, dialect.parentheses_comments)
    if body is None:
        return (True, True, True)
    body = body.upper()
    return tuple(axis in body for axis in dialect.axes)


def _changes_tool(line, dialect):
    """Whether a block of a tool-change hook makes the change: the M6 word
    (tool_change='m6'), or the T word that changes the tool itself."""
    body = _uncommented(line, dialect.parentheses_comments)
    if body is None:
        return False
    words = body.split()
    if dialect.tool_change == 'm6':
        return any(c.effect == 'tool_change' and c.code in words for c in dialect.commands)
    t = dialect.tool_word
    return any(w.startswith(t) and w[len(t) : len(t) + 1].isdigit() for w in words)


# Word grid for exact arc radii: 1/(2 x 10^9) output units holds every word of
# up to 9 decimals and half of one (lathe X words written as diameters).
_WORD_GRID = 2e9


def _on_word_grid(mm, unit):
    """The integer k such that ``mm`` is the value decoded from the word
    k / _WORD_GRID times ``unit``, or None when no word gives it."""
    k = round(mm / unit * _WORD_GRID)
    return k if abs(k) <= 9e15 and k / _WORD_GRID * unit == mm else None


def arc_radii(start, end, offset, unit):
    """Start radius, end radius and their mismatch (mm) of circular words in
    one plane: ``start`` and ``end`` are (u, v) positions in mm, ``offset``
    the centre offset words times ``unit``.

    Decided without the platform's libm, so every platform gets the same
    answer (issue #169). When every value is a word, the squared radii are
    exact integers on the word grid: exactly equal radii have error 0, so a
    zero tolerance stays strict. A start no word wrote is a binary64 value and
    is used as a controller does (centre = start + offset). Only correctly
    rounded operations are used; the Rust engine (``post_rounding::arc_radii``)
    computes the same bits."""
    grid = [_on_word_grid(value, unit) for value in (*start, *end, *offset)]
    if None not in grid:
        su, sv, eu, ev, iu, iv = grid
        a = iu * iu + iv * iv
        b = (eu - su - iu) ** 2 + (ev - sv - iv) ** 2
        scale = unit / _WORD_GRID
        ra, rb = math.sqrt(float(a)), math.sqrt(float(b))
        error = 0.0 if a == b else float(abs(a - b)) / (ra + rb) * scale
        return ra * scale, rb * scale, error
    center = (start[0] + offset[0], start[1] + offset[1])
    x, y = start[0] - center[0], start[1] - center[1]
    ex, ey = end[0] - center[0], end[1] - center[1]
    r1, r2 = math.sqrt(x * x + y * y), math.sqrt(ex * ex + ey * ey)
    return r1, r2, abs(r1 - r2)


def _kind(rapid, kind):
    """Decoded role: a rapid keeps its source role only as an oriented
    shift (the program validator requires the oriented stop before it)."""
    return kind if not rapid or kind == 'shift' else 'rapid'


@dataclass(frozen=True)
class GCodeDialect:
    """Declared word semantics, independent of any brand/profile name.

    Commands may be remapped or omitted. Unknown effects/syntax reject; there is
    no arbitrary "ignore this M code" escape. Subclass GCodeDecoder for a different
    language/model. A physical controller still needs manual/conformance evidence.
    """

    commands: tuple[Command, ...] = _DEFAULT_COMMANDS
    work_offsets: tuple[str, ...] = ('G54', 'G55', 'G56', 'G57', 'G58', 'G59')
    axes: tuple[str, ...] = ('X', 'Y', 'Z')
    centers: tuple[str, ...] = ('I', 'J', 'K')
    tool_word: str = 'T'
    length_word: str = 'H'
    feed_word: str = 'F'
    speed_word: str = 'S'
    parentheses_comments: bool = True
    # m6 preselection, direct_t, or lathe_t: one word T<nn><oo> selects tool
    # nn and applies its offset oo (FANUC/Centroid lathes, T0101).
    tool_change: str = 'm6'
    length_activation: str = 'explicit'  # explicit or tool_edge (per-tool D)
    # Accepted mismatch between an arc's start and end radius, as LinuxCNC
    # checks it (interp_arc.cc arc_data_ijk): |r1 - r2| <= radius_tolerance_mm,
    # or |r1 - r2| / max(r1, r2) <= radius_relative_tolerance with
    # |r1 - r2| <= 100 x radius_tolerance_mm. Defaults: LinuxCNC's documented
    # CENTER_ARC_RADIUS_TOLERANCE_MM (0.00127) and SPIRAL_RELATIVE_TOLERANCE
    # (0.001), so a stock LinuxCNC accepts every arc. Declare the machine's INI
    # value if it differs; 0 demands exactly consistent words.
    radius_tolerance_mm: float = 0.00127
    radius_relative_tolerance: float = 0.001
    # The start/end radius mismatch the post may WRITE (0: exactly consistent
    # words only, whatever the controller accepts; at most
    # radius_tolerance_mm). With it, arcs that have no exactly consistent
    # words at the output's decimals stay arcs (at most half a turn each);
    # the mismatch is charged to the block's deviation bound.
    arc_word_mismatch_mm: float = 0
    fixed_modes: tuple[str, ...] = ()
    # Word carrying the thread lead in a tap_cycle block (Centroid rigid G84
    # takes Q on every line); None writes the synchronized feed F instead.
    tap_pitch_word: str | None = None
    # Word of the D register in G41/G42 blocks.
    compensation_word: str = 'D'
    # G41/G42 and G40 go in the block of the straight XY move that turns
    # compensation on or off (FANUC 0i §14.4 start-up/cancel, Haas), not on a
    # line of their own (LinuxCNC, Centroid).
    compensation_with_move: bool = False
    # Lathes: G41/G42 carry no register word (the T word's offset holds the
    # nose radius and tip direction).
    compensation_register: bool = True
    # The word of a whole compensation amount in G41/G42 blocks, for
    # ThermalCut(compensation="control"): the program carries the part side
    # and the controller offsets it by this amount (half the kerf), written
    # in output units at the linear resolution, the G41/G42 on a block of
    # its own. WinCNC: 'O' (Users Guide, Controller 3.1, revision 3.1.04,
    # pp. 138-139: "G41 O# ... O# is the compensation amount on machines
    # without a tool changer"). None: compensation="control" is refused.
    compensation_amount_word: str | None = None
    # Dwell time word (seconds), its resolution and the controller's declared
    # maximum dwell (None: no dwell range is declared and any dwell is refused
    # by name).
    dwell_word: str = 'P'
    dwell_resolution_s: float = 0.001
    dwell_max_s: float | None = None
    # Canned drilling cycles: unit of the G82 dwell word P ('s', or 'ms' as
    # an integer: FANUC), and the controller's fixed return amounts: G83
    # rapids back down to peck_reentry_mm above the last peck, G73 rapids up
    # chip_break_lift_mm (LinuxCNC: 0.010 in for both; FANUC parameters
    # 5115/5114; Centroid parameters 83/73).
    cycle_dwell_unit: str = 's'
    peck_reentry_mm: float | None = 0.254
    chip_break_lift_mm: float | None = 0.254
    # Where the boring bar's cutting edge points after an oriented spindle
    # stop (M19, or inside G76), in work XY degrees from +X: the machine's
    # orientation angle plus how the bar is set in the spindle. G76 shifts the
    # opposite way, which the controller's shift direction must agree with
    # (FANUC parameter 5101 RD1/RD2, Centroid parameter 136). A setup premise.
    oriented_edge_deg: float | None = None
    # Beam tools (plasma torch, laser head) use the spindle words: the beam
    # fires with beam_effect ('spindle_cw' M3, or 'spindle_ccw' M4: GRBL
    # dynamic laser power) and S = power x beam_s_max / 100, and M5 turns it
    # off. None: beam tools are refused. Under 'spindle_ccw' the beam is off
    # while the machine stands still ("When not in motion, M4 dynamic mode
    # turns off the laser", Grbl v1.1 Laser Mode, gnea/grbl
    # doc/markdown/laser_mode.md, "Laser Mode Operation"), so a dwell under
    # it (a pierce delay) is refused by GCodePost.on_dwell and by the
    # decoder; a post for such a controller writes the dwell with the beam
    # on itself (examples/grbl_post.py).
    beam_s_max: float | None = None
    beam_effect: str = 'spindle_cw'
    # How this machine marks with its beam (ThermalMark), declared by its
    # owner; None: marking is refused.
    # 'power': the beam word at the marking power, S = power x beam_s_max /
    # 100 (a laser: GRBL v1.1 laser mode scales the laser power with S, in
    # M3 constant or M4 dynamic power mode). Nothing in the program tells a
    # marking beam word from a cutting one but its power, so the decoder
    # checks the power word and takes the role from the source event, as it
    # takes a fed move's kind.
    # 'mode': the controller selects a marking process (a marking current or
    # gas, a marker): its codes mark_mode and cut_mode, added with
    # GCodeDialect(beam_mark='mode').with_commands(mark_mode=..., cut_mode=...)
    # and required of a Machine's dialect, are written with the beam off, before the first marking beam and before
    # the first cutting beam of the program and at every change between
    # them. The decoder tracks the selected process from those codes alone.
    beam_mark: str | None = None
    # Lathes: X words are diameters (arc center I stays a radius, as FANUC
    # and Centroid lathes read it). False: X is the radius.
    x_diameter: bool = False
    thread_lead_word: str = 'K'
    height_control_word: str | None = None
    # The CSS rpm limit word in the G96 block (LinuxCNC: 'D', G96 D<max>
    # S<speed>); None when the dialect declares css_limit (G50 S<max> in its
    # own block) or no constant surface speed.
    css_limit_word: str | None = None
    # Probing back end (camlib.probe cycles), or None: probing is refused.
    # 'g38': LinuxCNC straight probes (docs/src/gcode/g-code.adoc, 2.9):
    # protected moves G38.3 then "O<n> IF [#5070 NE 0]" (ABORT,) - #5070 is 1
    # when the probe tripped, (ABORT,) stops the program with an error
    # (interp_convert.cc convert_comment) - measuring moves G38.2 (error if
    # nothing is touched), results from #5061-#5063 ("in the current work
    # coordinate system") into G10 L2 / G10 L10 / G10 L1. Needs a G38 probe
    # input wired to motion.probe-input, and no G5x rotation (R) in effect.
    # 'inspection_plus': Renishaw Inspection Plus macros called with G65
    # (H-2000-6031, H-2000-6222): O9810 protected positioning, O9811 single
    # surface, O9812 pocket, O9814 bore, O9815 inside corner, with S (the work
    # offset to correct, S1..S6 = G54..G59) and Q (the overtravel). Their
    # feeds follow the installed fast feed #119: probe_fast_feed_mm_min.
    probing: str | None = None
    # Inspection Plus: the installed fast feed #119 (settings macro O9724).
    # The macros approach a surface at 0.6 x #119 and position at #119 in XY
    # and 0.6 x #119 in Z (H-2000-6031 chapter 9, "Feedrates").
    probe_fast_feed_mm_min: float | None = None
    # Inspection Plus: whether each cycle is wrapped in the probe on/off
    # macros O9832/O9833 (installations that switch the probe on).
    probe_switching: bool = False

    def __post_init__(self):
        for key in ('commands', 'work_offsets', 'axes', 'centers', 'fixed_modes'):
            values = tuple(islice(iter(getattr(self, key)), 129))
            if len(values) > 128:
                raise ValueError('dialect definition cap')
            object.__setattr__(self, key, values)
        if len(self.axes) != 3 or len(self.centers) != 3 or not 1 <= len(self.work_offsets) <= 9:
            raise ValueError('three Cartesian axes and 1..9 work offsets required')
        letters = (*self.axes, *self.centers, self.tool_word, self.length_word, self.feed_word, self.speed_word)
        if len(set(letters)) != len(letters) or any(not re.fullmatch('[A-Z]', v) or v in 'GMN' for v in letters):
            raise ValueError('dialect word addresses must be distinct uppercase letters')
        if self.tap_pitch_word is not None and (
            not re.fullmatch('[A-Z]', self.tap_pitch_word) or self.tap_pitch_word in (*letters, 'G', 'M', 'N', 'R')
        ):
            raise ValueError('tap_pitch_word must be a free uppercase letter')
        if self.compensation_amount_word is not None and (
            not re.fullmatch('[A-Z]', self.compensation_amount_word)
            or self.compensation_amount_word in (*letters, 'G', 'M', 'N', self.compensation_word)
            or self.compensation_with_move
        ):
            raise ValueError(
                'compensation_amount_word must be a free uppercase letter (not the register word), '
                'and the amount is written with G41/G42 on a block of their own (compensation_with_move=False)'
            )
        # Numeric safety: dwell ticks (seconds / step, and whole milliseconds
        # when cycle_dwell_unit == 'ms') stay exact binary64 integers (<= 2^53)
        # so counting up to the next representable tick never loses precision or
        # overflows. The control's own maximum is the declared dwell_max_s.
        tick_step = min(self.dwell_resolution_s, 1e-3) if self.cycle_dwell_unit == 'ms' else self.dwell_resolution_s
        if (
            not re.fullmatch('[A-Z]', self.dwell_word)
            or self.dwell_word in (*letters, 'G', 'M', 'N')
            or isinstance(self.dwell_resolution_s, bool)
            or not (math.isfinite(self.dwell_resolution_s) and 0 < self.dwell_resolution_s <= 1)
            or (
                self.dwell_max_s is not None
                and (
                    isinstance(self.dwell_max_s, bool)
                    or not isinstance(self.dwell_max_s, (int, float))
                    or not (
                        math.isfinite(self.dwell_max_s)
                        and self.dwell_resolution_s <= self.dwell_max_s
                        and math.isfinite(self.dwell_max_s / tick_step)
                        and self.dwell_max_s / tick_step <= (1 << 53)
                    )
                )
            )
        ):
            raise ValueError('invalid declared dwell word/resolution/maximum')
        if not re.fullmatch('[A-Z]', self.thread_lead_word) or self.thread_lead_word in (
            *self.axes,
            self.tool_word,
            self.length_word,
            self.speed_word,
            'G',
            'M',
            'N',
        ):
            # A center word (LinuxCNC G33 K) or the feed word (G32 F) is fine:
            # a threading block has neither an arc center nor a feed.
            raise ValueError(
                'thread_lead_word must be an uppercase letter that is not an axis, tool, length or speed word'
            )
        if self.cycle_dwell_unit not in ('s', 'ms'):
            raise ValueError("cycle_dwell_unit must be 's' or 'ms'")
        # Numeric safety only: positive and finite; the return amount is the
        # controller's declared parameter (e.g. Haas Setting 22, FANUC
        # 5115/5114, Centroid 83/73).
        for value in (self.peck_reentry_mm, self.chip_break_lift_mm):
            if value is not None and (isinstance(value, bool) or not (math.isfinite(value) and 0 < value)):
                raise ValueError('canned cycle return amounts must be positive millimetres')
        declared = {c.effect for c in self.commands}
        if self.beam_s_max is not None and not (math.isfinite(self.beam_s_max) and 0 < self.beam_s_max <= 1e6):
            raise ValueError('beam_s_max must be a positive S value')
        if self.beam_effect not in ('spindle_cw', 'spindle_ccw'):
            raise ValueError("beam_effect must be 'spindle_cw' or 'spindle_ccw'")
        if self.beam_mark not in (None, 'power', 'mode'):
            raise ValueError(
                "beam_mark must be None, 'power' (the beam word at the marking power) or 'mode' "
                '(declared mark_mode and cut_mode codes)'
            )
        # The codes of beam_mark='mode' are added with with_commands, so a
        # dialect may still lack them; a Machine may not (Machine.__post_init__).
        if self.beam_mark != 'mode' and declared & {'mark_mode', 'cut_mode'}:
            raise ValueError("mark_mode and cut_mode are the process codes of beam_mark='mode'")
        if self.beam_mark is not None and self.beam_s_max is None:
            raise ValueError('beam_mark needs a declared beam (beam_s_max)')
        if self.height_control_word is not None and not re.fullmatch(r'[A-Z][0-9]+', self.height_control_word):
            raise ValueError('height_control_word must be one address with an integer, e.g. P2')
        if self.oriented_edge_deg is not None and not (
            math.isfinite(self.oriented_edge_deg) and abs(self.oriented_edge_deg) <= 360
        ):
            raise ValueError('oriented_edge_deg must be finite, within +-360 degrees')
        if declared & {'spindle_orient', 'fine_bore_cycle'} and self.oriented_edge_deg is None:
            raise ValueError(
                'declare oriented_edge_deg (where the bar\'s edge points after the '
                'oriented stop) with spindle_orient/fine_bore_cycle'
            )
        if (
            'peck_cycle' in declared
            and self.peck_reentry_mm is None
            or 'chip_break_cycle' in declared
            and self.chip_break_lift_mm is None
        ):
            raise ValueError(
                'declare the controller return amount (peck_reentry_mm/chip_break_lift_mm) of each pecking cycle'
            )
        if self.tool_change not in ('m6', 'direct_t', 'lathe_t') or self.length_activation not in (
            'explicit',
            'tool_edge',
        ):
            raise ValueError('unsupported declared tool/length policy')
        if not math.isfinite(self.radius_tolerance_mm) or not 0 <= self.radius_tolerance_mm <= 0.005:
            raise ValueError('invalid declared circle radius tolerance')
        if not math.isfinite(self.radius_relative_tolerance) or not 0 <= self.radius_relative_tolerance <= 0.001:
            raise ValueError('invalid declared relative circle radius tolerance')
        if (
            not math.isfinite(self.arc_word_mismatch_mm)
            or not 0 <= self.arc_word_mismatch_mm <= self.radius_tolerance_mm
        ):
            raise ValueError('arc_word_mismatch_mm must be within 0..radius_tolerance_mm (what the controller accepts)')
        if 'css_on' in declared:
            if ('css_limit' in declared) == (self.css_limit_word is not None):
                raise ValueError(
                    'declare the constant surface speed rpm limit one way: css_limit (G50 S, own block) '
                    'or css_limit_word (in the G96 block), not both'
                )
            if 'rpm_mode' not in declared or 'rpm_mode' in self.fixed_modes:
                raise ValueError('constant surface speed needs the rpm mode (G97) to cancel it')
        if self.probing not in (None, 'g38', 'inspection_plus'):
            raise ValueError("probing must be None, 'g38' (LinuxCNC) or 'inspection_plus' (Renishaw macros)")
        if (self.probing == 'inspection_plus') != (self.probe_fast_feed_mm_min is not None) or (
            self.probe_switching and self.probing != 'inspection_plus'
        ):
            raise ValueError(
                'declare probe_fast_feed_mm_min (#119) and probe_switching exactly with inspection_plus probing'
            )
        # Numeric safety only: positive and finite; Machine.__post_init__ holds
        # probe_fast_feed_mm_min to Machine.max_feed_mm_min.
        if self.probe_fast_feed_mm_min is not None and (
            isinstance(self.probe_fast_feed_mm_min, bool)
            or not (math.isfinite(self.probe_fast_feed_mm_min) and 0 < self.probe_fast_feed_mm_min)
        ):
            raise ValueError('probe_fast_feed_mm_min must be a positive feed')
        if self.css_limit_word is not None and (
            not re.fullmatch('[A-Z]', self.css_limit_word) or self.css_limit_word in (*letters, 'G', 'M', 'N')
        ):
            raise ValueError('css_limit_word must be a free uppercase letter')
        if 'feed_per_rev' in declared and ('feed_per_minute' not in declared or 'feed_per_minute' in self.fixed_modes):
            raise ValueError('feed per revolution needs the feed per minute mode (G94/G98) to return to')
        known = {v.effect for v in _DEFAULT_COMMANDS} | _OPTIONAL_EFFECTS | _CYCLE_EFFECTS | _LATHE_EFFECTS
        if not set(self.fixed_modes) <= _REQUIRED - {'units', 'plane', 'length', 'spindle_off', 'coolant_off'}:
            raise ValueError('only invariant modal semantics may be declared fixed')
        codes = []
        for command in (*self.commands, *(Command('work_offset', code) for code in self.work_offsets)):
            if command.effect not in known | {'work_offset'}:
                raise ValueError('unknown command effect')
            if not re.fullmatch(r'(?:[GM][0-9]+(?:\.[0-9]+)?|[A-Z_]+)', command.code) and not (
                command.effect == 'length_off' and command.code == self.length_word + '0'
            ):
                raise ValueError('command must be a numeric G/M code or standalone keyword')
            token = (command.code[0], float(command.code[1:])) if command.code[1:2].isdigit() else command.code
            if token in codes:
                raise ValueError('duplicate dialect command code')
            codes.append(token)
        if any(not re.fullmatch(r'G[0-9]+(?:\.[0-9]+)?', s) for s in self.work_offsets):
            raise ValueError('work offsets require numeric G codes')

    def compensation_word_free(self):
        return bool(re.fullmatch('[A-Z]', self.compensation_word)) and self.compensation_word not in (
            *self.axes,
            *self.centers,
            self.tool_word,
            self.length_word,
            self.feed_word,
            self.speed_word,
            'G',
            'M',
            'N',
        )

    @classmethod
    def linuxcnc(cls, **changes):
        """The LinuxCNC 2.9 dialect (RS274NGC words, G54-G59, M6/G43, arc
        tolerances from its documented defaults), with optional changes."""
        return replace(cls().with_commands(cycle_return_r='G99'), **changes)

    def radius_accepts(self, r1, r2, error=None):
        """Whether the controller accepts circular words whose start and end
        radii are r1 and r2 (see radius_tolerance_mm). ``error`` is their
        mismatch when computed exactly (``arc_radii``); default |r1 - r2|."""
        if error is None:
            error = abs(r1 - r2)
        return error <= self.radius_tolerance_mm or (
            error <= 100 * self.radius_tolerance_mm and error <= self.radius_relative_tolerance * max(r1, r2)
        )

    def code(self, effect):
        for command in self.commands:
            if command.effect == effect:
                return command.code
        raise ValueError(f'dialect does not declare {effect}')

    def with_commands(self, **codes):
        """Copy with selected semantic codes changed; None removes a command."""
        commands = [
            Command(c.effect, codes.get(c.effect, c.code))
            for c in self.commands
            if codes.get(c.effect, c.code) is not None
        ]
        commands.extend(
            Command(k, v) for k, v in codes.items() if k not in {c.effect for c in self.commands} and v is not None
        )
        return replace(self, commands=tuple(commands))


@dataclass(frozen=True)
class Machine:
    """A real machine, as its owner declares it. The engine assumes nothing:
    the controller dialect, output units and precision, feed/spindle/rapid
    limits, tool and register ranges, tool-change behaviour and capabilities
    (planes, arcs, helices, tool changes, coolant) are all required."""

    name: str
    tools: tuple[ToolSetting, ...]
    dialect: GCodeDialect = field(kw_only=True)
    work_offset: int = 1
    frame: WorkFrame = WorkFrame()
    work_to_machine: WorkFrame = WorkFrame()
    tip_travel_mm: tuple | None = None
    # The spindle gauge line's travel in machine coordinates, (min, max): the
    # machine's own axis travel (soft limits act on the machine position,
    # whatever length offset is active). Each tool's tip travel is that box
    # lowered along machine Z by the tool's gauge length, so tools of
    # different lengths are each checked against their own. Instead of
    # tip_travel_mm (the tip box of one tool length); not on a lathe.
    gauge_travel_mm: tuple | None = field(default=None, kw_only=True)
    output_units: str = field(kw_only=True)
    decimals: int = field(kw_only=True)
    tolerance_mm: float = 0.01
    feed_tolerance_mm_min: float = 0.1
    traverse_feed_mm_min: float | None = None
    max_feed_mm_min: float = field(kw_only=True)
    max_spindle_rpm: float = field(kw_only=True)
    planes: tuple[str, ...] = field(kw_only=True)
    arcs: bool = field(kw_only=True)
    helices: bool = field(kw_only=True)
    max_sweep_rad: float = field(kw_only=True)
    max_tool_number: int = field(kw_only=True)
    max_length_register: int = field(kw_only=True)
    tool_changes: bool = field(kw_only=True)
    flood: bool = field(kw_only=True)
    mist: bool = field(kw_only=True)
    revision: str = '1'
    # Tip pose after a tool change: 'table' (each ToolSetting states it),
    # 'preserve_tip' (it stays where it was), 'preserve_spindle' (the
    # spindle stays where it was: the tip moves along Z by the old gauge
    # length minus the new one), 'z_home' (M6 sends the spindle gauge line
    # to machine Z tool_change_home_z_mm, XY unchanged), or, on a lathe,
    # 'preserve_carriage' (the T word only applies the new offset and no axis
    # moves: the controlled point moves by the new tool's
    # ToolSetting.carriage_to_tip_mm minus the old one's; or, with
    # tool_change_tip_within_mm, to somewhere within that bound).
    tool_change_position_mode: str = field(kw_only=True)
    tool_change_home_z_mm: float | None = None
    # The machine's rapid traverse rate: nominal time of G0 moves in playback.
    rapid_mm_min: float = field(kw_only=True)
    # Nominal source/decoded curve limit, not a controller timing/blending model.
    max_normal_accel_mm_s2: float | None = None
    max_axis_feed_mm_min: tuple | None = None
    motion_policy: MotionPolicy | None = None
    schedule_post_feeds: bool = False
    crash_model: object | None = None
    # With tool_change_position_mode='preserve_carriage', when the tools'
    # offsets are only in the control's offset table: (x radius, z) mm, how
    # far any tool's controlled point on this tool post can be from any
    # other's. After a T word the new tool's point is then known only to be
    # within that of where the old one's was: the next block must be the
    # rapid of X and Z to the program's start position, and no
    # ToolSetting.carriage_to_tip_mm is read. Never assumed: None (the
    # default) is the exact form, placed by each tool's carriage_to_tip_mm.
    tool_change_tip_within_mm: tuple | None = None
    # Decimals of the thread lead word (G32/G33 F or K), where the control
    # reads a lead finer than its axis words: FANUC lathes read the G32 lead
    # to 4 decimals of a millimetre and 6 of an inch at increment system
    # IS-B, whose axis words have 3 and 4 (FANUC Series 0i-MODEL F for Lathe
    # System Operator's Manual, B-64604EN-1/01, 3.2 "Constant lead threading
    # (G32)", Table 3.2 (a) "Ranges of lead sizes that can be specified",
    # p. 25). None: the lead is written at `decimals`, as every word.
    thread_lead_decimals: int | None = field(default=None, kw_only=True)

    def __post_init__(self):
        if self.dialect.beam_mark == 'mode' and not {'mark_mode', 'cut_mode'} <= {
            c.effect for c in self.dialect.commands
        }:
            raise ValueError(
                "beam_mark='mode' needs the controller's process codes: with_commands(mark_mode=..., cut_mode=...)"
            )
        if self.crash_model is not None:
            from .machine import MachineModel

            if not isinstance(self.crash_model, MachineModel):
                raise TypeError("crash_model must be camlib.machine.MachineModel")
            object.__setattr__(self, "crash_model", deepcopy(self.crash_model))
        if self.schedule_post_feeds and self.motion_policy is None:
            raise ValueError('schedule_post_feeds requires an explicit motion_policy')
        if self.motion_policy is not None and not isinstance(self.motion_policy, MotionPolicy):
            raise TypeError('motion_policy must be MotionPolicy')
        if not isinstance(self.tools, (list, tuple)):
            raise TypeError('machine tools must be a list or tuple (a finite collection)')
        tools = tuple(
            t if t.position_after_mm is None else replace(t, position_after_mm=tuple(t.position_after_mm))
            for t in self.tools
        )
        tools = tuple(
            t if t.carriage_to_tip_mm is None else replace(t, carriage_to_tip_mm=tuple(t.carriage_to_tip_mm))
            for t in tools
        )
        object.__setattr__(self, 'tools', tools)
        for name in ('frame', 'work_to_machine'):
            value = getattr(self, name)
            object.__setattr__(
                self, name, WorkFrame(*(tuple(getattr(value, key)) for key in ('origin_mm', 'x', 'y', 'z')))
            )
        if not isinstance(self.planes, (list, tuple)):
            raise TypeError('machine planes must be a list or tuple')
        if len(set(self.planes)) != len(self.planes) or not set(self.planes) <= {'xy', 'xz', 'yz'}:
            raise ValueError("machine planes are distinct values from 'xy', 'xz', 'yz'")
        object.__setattr__(self, 'planes', tuple(self.planes))
        if not self.name or len(self.name) > 128 or not self.revision or len(self.revision) > 128:
            raise ValueError('machine needs bounded name/revision')
        if not tools or not isinstance(self.dialect, GCodeDialect):
            raise ValueError('machine needs at least one tool and a declared dialect')
        if self.tool_change_position_mode not in (
            'table',
            'preserve_tip',
            'preserve_spindle',
            'preserve_carriage',
            'z_home',
        ):
            raise ValueError(
                'tool_change_position_mode must be table, preserve_tip, preserve_spindle, preserve_carriage or z_home'
            )
        if self.tool_change_position_mode == 'preserve_carriage':
            # A lathe whose T word only applies the new tool's offset: the
            # carriage stays, the controlled point moves by the difference
            # of the two tools' offsets from the carriage reference.
            if self.dialect.tool_change != 'lathe_t':
                raise ValueError(
                    'tool_change_position_mode preserve_carriage is a lathe tool change (a T<nn><oo> word that '
                    'only applies the new offset); a milling spindle that stays is preserve_spindle'
                )
            for t in tools:
                offset = t.carriage_to_tip_mm
                if offset is None and self.tool_change_tip_within_mm is not None:
                    # The stated bound stands in for the offsets: none is read.
                    continue
                if offset is None:
                    raise ValueError(
                        'tool_change_position_mode "preserve_carriage" needs each ToolSetting.carriage_to_tip_mm '
                        "(the tool's controlled point from the carriage reference, x radius and z), and tool "
                        f'{t.tool!r} has none: camlib assumes no offset; state it, or state how far any '
                        "tool's tip can be from any other's on the tool post (tool_change_tip_within_mm)"
                    )
                if (
                    len(offset) != 2
                    or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in offset)
                    or not all(math.isfinite(v) and abs(v) <= 1e6 for v in offset)
                ):
                    raise ValueError(f'tool {t.tool!r}: carriage_to_tip_mm must be finite (x radius, z) values')
        if self.tool_change_tip_within_mm is not None:
            if self.tool_change_position_mode != 'preserve_carriage':
                raise ValueError(
                    'tool_change_tip_within_mm bounds where a tool change that moves no axis leaves the new '
                    'tool: it belongs to tool_change_position_mode "preserve_carriage", and only to it'
                )
            try:
                bound = tuple(self.tool_change_tip_within_mm)
            except TypeError:
                bound = ()
            if (
                len(bound) != 2
                or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in bound)
                or not all(math.isfinite(v) and 0 <= v <= 1e6 for v in bound)
            ):
                raise ValueError(
                    'tool_change_tip_within_mm is (x radius, z): two finite distances in millimetres, not '
                    "negative (how far any tool's tip can be from any other's on the tool post)"
                )
            object.__setattr__(self, 'tool_change_tip_within_mm', (float(bound[0]), float(bound[1])))
        if self.tool_change_position_mode == 'preserve_spindle':
            # The tip moves along the spindle axis by the difference of the
            # gauge lengths: the tool axis must be work Z, and the tool must
            # be changed by a spindle tool change (not a lathe turret index).
            if tuple(self.work_to_machine.z) != (0, 0, 1):
                raise ValueError('tool_change_position_mode preserve_spindle needs the work Z axis along machine Z')
            if self.dialect.tool_change == 'lathe_t':
                raise ValueError(
                    'tool_change_position_mode preserve_spindle is a spindle tool change; '
                    "a lathe turret declares each tool's position (table)"
                )
            if self.dialect.length_activation == 'tool_edge':
                raise ValueError(
                    'tool_change_position_mode preserve_spindle is not modelled for cutting-edge (T/D) length '
                    "selection; declare each tool's position (table)"
                )
        if self.tool_change_position_mode == 'table':
            for t in tools:
                if t.position_after_mm is None:
                    raise ValueError(
                        f'tool_change_position_mode "table" needs each ToolSetting.position_after_mm (the tip after '
                        f"that tool's change), and tool {t.tool!r} has none: state it, or declare where the tool "
                        'change leaves the spindle (z_home with tool_change_home_z_mm)'
                    )
        if (self.tool_change_position_mode == 'z_home') != (self.tool_change_home_z_mm is not None) or (
            self.tool_change_home_z_mm is not None
            and not (math.isfinite(self.tool_change_home_z_mm) and abs(self.tool_change_home_z_mm) <= 1e6)
        ):
            raise ValueError(
                "z_home tool changes need tool_change_home_z_mm (the gauge line's machine Z after M6), and only they"
            )
        if self.tool_change_position_mode == 'z_home' and tuple(self.work_to_machine.z) != (0, 0, 1):
            raise ValueError('z_home tool changes need a work frame aligned with machine Z')
        if not math.isfinite(self.rapid_mm_min) or not 0 < self.rapid_mm_min <= 1e6:
            raise ValueError('rapid_mm_min must be the positive, finite rapid traverse rate')
        if self.output_units not in ('mm', 'inch') or not isinstance(self.decimals, int) or not 2 <= self.decimals <= 9:
            raise ValueError('invalid machine output units/precision')
        if self.thread_lead_decimals is not None and (
            type(self.thread_lead_decimals) is not int or not self.decimals <= self.thread_lead_decimals <= 9
        ):
            raise ValueError(
                f'thread_lead_decimals {self.thread_lead_decimals!r} must be a whole number from decimals '
                f'({self.decimals}) to 9: the decimals the control reads in a thread lead word'
            )
        for name in ('tolerance_mm', 'feed_tolerance_mm_min'):
            value = getattr(self, name)
            if not math.isfinite(value) or not 1e-9 <= value <= 0.1:
                raise ValueError(f'{name} must be finite and in [1e-9, .1]')
        # Declared machine limit: the probe macro's fast feed (#119) is at
        # most Machine.max_feed_mm_min.
        if self.dialect.probe_fast_feed_mm_min is not None:
            if (
                isinstance(self.max_feed_mm_min, bool)
                or not isinstance(self.max_feed_mm_min, (int, float))
                or not math.isfinite(self.max_feed_mm_min)
                or self.max_feed_mm_min <= 0
            ):
                raise ValueError(
                    'probing: inspection_plus probing requires a positive finite maximum feed '
                    '(GCodeDialect.probe_fast_feed_mm_min, Machine.max_feed_mm_min)'
                )
            if self.dialect.probe_fast_feed_mm_min > self.max_feed_mm_min:
                raise ValueError(
                    f"probing: the probe macro's fast feed {self.dialect.probe_fast_feed_mm_min} mm/min is above the "
                    f"machine's maximum feed {self.max_feed_mm_min} mm/min "
                    '(GCodeDialect.probe_fast_feed_mm_min, Machine.max_feed_mm_min)'
                )
        if self.traverse_feed_mm_min is not None and (
            not math.isfinite(self.traverse_feed_mm_min) or not 0 < self.traverse_feed_mm_min <= self.max_feed_mm_min
        ):
            raise ValueError(
                f'traverse_feed_mm_min {self.traverse_feed_mm_min} mm/min must be positive, finite and at most the '
                f"machine's maximum feed {self.max_feed_mm_min} mm/min (max_feed_mm_min)"
            )
        if self.max_normal_accel_mm_s2 is not None and (
            isinstance(self.max_normal_accel_mm_s2, bool)
            or not math.isfinite(self.max_normal_accel_mm_s2)
            or not self.max_normal_accel_mm_s2 > 0
        ):
            # Numeric safety only: the value is the machine's (#429).
            raise ValueError('max_normal_accel_mm_s2 must be positive and finite')
        if self.max_axis_feed_mm_min is not None:
            limits = tuple(islice(iter(self.max_axis_feed_mm_min), 4))
            if len(limits) != 3 or any(
                isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not v > 0
                for v in limits
            ):
                # Numeric safety only: the values are the machine's (#429).
                raise ValueError('max_axis_feed_mm_min requires three positive finite axis limits')
            object.__setattr__(self, 'max_axis_feed_mm_min', limits)
        unit = 25.4 if self.output_units == 'inch' else 1
        if math.sqrt(3) * 0.5 * unit * 10**-self.decimals > self.tolerance_mm:
            raise ValueError('coordinate rounding exceeds tolerance_mm; increase decimals or tolerance')
        if not 1 <= self.work_offset <= len(self.dialect.work_offsets):
            raise ValueError('work offset absent from dialect')
        if len({t.tool for t in tools}) != len(tools):
            raise ValueError('machine tool identities must be unique')
        physical_keys = {
            (t.number, t.length_register) if self.dialect.length_activation == 'tool_edge' else t.number for t in tools
        }
        if len(physical_keys) != len(tools):
            raise ValueError('machine tool numbers (or tool/edge pairs) must be unique')
        if self.dialect.length_activation == 'explicit' and len({t.length_register for t in tools}) != len(tools):
            raise ValueError('global length registers must be unique (tool_edge registers are per tool)')
        for t in tools:
            if not 1 <= t.number <= self.max_tool_number or not 1 <= t.length_register <= self.max_length_register:
                raise ValueError('tool/length number exceeds machine limits')
        # Frozen dataclasses must not retain caller-owned lists in identity/state.
        if self.tip_travel_mm is not None:
            object.__setattr__(self, 'tip_travel_mm', tuple(tuple(p) for p in self.tip_travel_mm))
        if self.gauge_travel_mm is not None:
            if self.tip_travel_mm is not None:
                raise ValueError(
                    'machine travel is declared once: tip_travel_mm (the tip box of one tool length) or '
                    "gauge_travel_mm (the spindle gauge line's box, checked per tool)"
                )
            if tuple(self.work_to_machine.z) != (0, 0, 1):
                raise ValueError('gauge_travel_mm needs a work frame aligned with machine Z')
            if self.dialect.tool_change == 'lathe_t' or self.dialect.x_diameter:
                raise ValueError(
                    "gauge_travel_mm is a milling spindle's gauge-line travel; a lathe declares tip_travel_mm"
                )
            travel = tuple(tuple(float(v) for v in p) for p in self.gauge_travel_mm)
            if (
                len(travel) != 2
                or any(len(p) != 3 or not all(math.isfinite(v) for v in p) for p in travel)
                or any(a >= b for a, b in zip(*travel))
            ):
                raise ValueError(
                    'gauge_travel_mm is (min, max): two finite machine points, min below max on every axis'
                )
            object.__setattr__(self, 'gauge_travel_mm', travel)

    def to_dict(self):
        """The machine as JSON-ready data: every field, with the optional
        settings that are unset left out. A posted run records this as its
        ``definition["machine"]``; the Rust post (``camlib.post.post_job``,
        the ``cam-post`` command) reads it. The crash model is its
        ``crash_model``."""
        data = asdict(self)
        for key in (
            'max_normal_accel_mm_s2',
            'max_axis_feed_mm_min',
            'motion_policy',
            'crash_model',
            'gauge_travel_mm',
            'tool_change_tip_within_mm',
            'thread_lead_decimals',
        ):
            if data[key] is None:
                data.pop(key)
        if not self.schedule_post_feeds:
            data.pop('schedule_post_feeds')
        for tool in data['tools']:
            if tool['carriage_to_tip_mm'] is None:
                tool.pop('carriage_to_tip_mm')
        if data['dialect']['dwell_max_s'] is None:
            data['dialect'].pop('dwell_max_s')
        if data['dialect']['beam_mark'] is None:
            data['dialect'].pop('beam_mark')
        if not data['dialect']['arc_word_mismatch_mm']:
            data['dialect'].pop('arc_word_mismatch_mm')
        if data['dialect']['compensation_amount_word'] is None:
            data['dialect'].pop('compensation_amount_word')
        return data

    def schedule(self, program, *, adjust_feeds=True, cancel=None):
        """Limit feeds and estimate motion time using the explicitly authored policy."""
        from .dynamics import schedule

        return schedule(program, self, adjust_feeds=adjust_feeds, cancel=cancel)

    def schedule_events(self, header, events, *, adjust_feeds=True, cancel=None):
        """Collect a native/typed event source for complete-program lookahead."""
        from .dynamics import schedule_events

        return schedule_events(header, events, self, adjust_feeds=adjust_feeds, cancel=cancel)

    def verification_limits(self):
        """Source nominal-curve limits; controller/junction dynamics stay unchecked."""
        from .verification import MachineLimits

        if self.gauge_travel_mm is not None:
            return MachineLimits.gauge_line(
                *self.gauge_travel_mm, self.max_feed_mm_min, self.max_normal_accel_mm_s2, self.max_axis_feed_mm_min
            )
        if self.tip_travel_mm is None:
            raise ValueError('verification_limits requires explicit tip_travel_mm or gauge_travel_mm')
        return MachineLimits(
            *self.tip_travel_mm, self.max_feed_mm_min, self.max_normal_accel_mm_s2, self.max_axis_feed_mm_min
        )

    def capabilities(self):
        return dict(
            id='python_machine',
            planes=self.planes,
            arcs=self.arcs,
            helices=self.helices,
            max_sweep_rad=self.max_sweep_rad,
            max_feed_mm_min=self.max_feed_mm_min,
            max_spindle_rpm=self.max_spindle_rpm,
            max_tool_number=self.max_tool_number,
            max_length_register=self.max_length_register,
            max_work_offset=len(self.dialect.work_offsets),
            tool_changes=self.tool_changes,
            flood=self.flood,
            mist=self.mist,
        )


def _tool_radii(tools):
    """Each tool assembly's cutter radius (a probe's stylus ball), by id."""
    radii = {}
    for t in tools:
        cutter = t['cutter'] if isinstance(t, dict) else t.cutter
        diameter = cutter['diameter_mm'] if isinstance(cutter, dict) else cutter.diameter_mm
        radii[t['id'] if isinstance(t, dict) else t.id] = diameter / 2
    return radii


def _plain_value(value):
    if hasattr(value, 'items'):
        return {k: _plain_value(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain_value(v) for v in value]
    return value


def _curve(data):
    """A typed curve from its dict."""
    c = dict(data)
    kind = c.pop('kind')
    for k in ('start', 'end', 'center'):
        if k in c:
            c[k] = tuple(c[k])
    return {'line': Line, 'arc': Arc, 'helix': Helix}[kind](**c)


@dataclass(frozen=True)
class StretchMove:
    """A move of a compensated stretch as read so far: the ``index``-th
    written move, known once the stretch is read (``end_stretch``)."""

    index: int


def _typed(data):
    if data['kind'] == 'motion':
        m = dict(data['motion'])
        c = dict(m.pop('curve'))
        kind = c.pop('kind')
        for k in ('start', 'end', 'center'):
            if k in c:
                c[k] = tuple(c[k])
        return Motion(curve={'line': Line, 'arc': Arc, 'helix': Helix}[kind](**c), **m)
    value = dict(data)
    kind = value.pop('kind')
    if 'position_after_mm' in value:
        value['position_after_mm'] = tuple(value['position_after_mm'])
    return {
        'tool_change': ToolChange,
        'work_offset': WorkOffset,
        'spindle': Spindle,
        'coolant': Coolant,
        'stop': Stop,
        'dwell': Dwell,
        'cycle': Cycle,
        'cutter_compensation': CutterCompensation,
        'spindle_orient': SpindleOrient,
        'beam': Beam,
        'beam_mark': BeamMark,
        'beam_start': BeamStart,
        'height_control': HeightControl,
        'surface_speed': SurfaceSpeed,
        'feed_per_rev': FeedPerRev,
        'probe': Probe,
    }[kind](**value)


_ATOMS = (int, float, complex, str, bytes, bool, type(None))


def _immutable(value):
    t = type(value)
    if t in _ATOMS:
        return True
    if t is tuple or t is frozenset:
        return all(_immutable(v) for v in value)
    return False


class _TransactionCopy:
    """Deep copies for transactional batches (the post and decoder are copied
    before every checked batch so a refused batch changes nothing). Values
    that cannot change (atoms, and tuples and frozensets of them) are
    shared; every other value is deep-copied, as copy.deepcopy would. A
    subclass with its own pickling state (__getstate__/__setstate__,
    __reduce__, __slots__) is copied by copy.deepcopy's own rules."""

    def __deepcopy__(self, memo):
        import copy

        cls = type(self)
        if (
            cls.__reduce_ex__ is not object.__reduce_ex__
            or cls.__reduce__ is not object.__reduce__
            or cls.__getstate__ is not object.__getstate__
            or hasattr(cls, '__setstate__')
            or any('__slots__' in vars(k) for k in cls.__mro__)
        ):
            return copy._reconstruct(self, memo, *self.__reduce_ex__(4))
        new = cls.__new__(cls)
        memo[id(self)] = new
        state = new.__dict__
        for key, value in self.__dict__.items():
            state[key] = value if _immutable(value) else deepcopy(value, memo)
        return new


def _machine_memo(machine):
    """The machine and the immutable definitions it owns (dialect, tool
    table), shared by every copy of a post or decoder bound to it."""
    memo = {id(machine): machine, id(machine.dialect): machine.dialect}
    for tool in machine.tools:
        memo[id(tool)] = tool
    return memo


def _dark_dwell(dialect, seconds):
    """The refusal of a dwell under a beam fired with M4 (beam_effect
    'spindle_ccw'): GRBL's dynamic laser power, where "When not in motion,
    M4 dynamic mode turns off the laser" (Grbl v1.1 Laser Mode,
    doc/markdown/laser_mode.md, "Laser Mode Operation"; spindle_control.c
    spindle_set_state sets the power to zero for M4 in laser mode). The beam
    would be off for the whole dwell."""
    code = dialect.code('spindle_ccw')
    return (
        f'dwell {seconds} s with the beam fired by {code}: this beam is off while the machine stands still '
        f'({code} is dynamic laser power, Grbl v1.1 Laser Mode), so the dwell would pierce nothing. '
        'Plan with pierce_delay_s=0, or post with a post that holds the beam on for the dwell '
        '(examples/grbl_post.py writes it at constant power)'
    )


class PostProcessor(_TransactionCopy):
    """Subclass in any normal .py file. Hooks emit blocks or return an iterable.

    Mutable hook state must belong to this instance and be deepcopy-compatible.
    External side effects/global variables are not transactional or sandboxed.
    """

    version = '1'

    def __init__(self, machine):
        self.machine = machine
        # Optional setup tolerance in mm (set by PostEngine.begin when given,
        # e.g. TurningSetup.tolerance_mm): bounds circular word selection to
        # min(machine.tolerance_mm, setup_tolerance_mm).
        self.setup_tolerance_mm = None
        self._lines = []
        self._limit = 8
        self._modal = {}
        # The plane the program has selected so far (None: none written yet).
        self._plane = None
        # Per work axis: still where the controller placed it (the start
        # pose, or a tool change's machine position), with no block written
        # since that names it. Set by _call from the blocks each hook writes.
        self._placed = (False, False, False)
        # The operation currently being posted (for dwell refusals that name it).
        self._operation = None

    def emit(self, *words):
        line = ' '.join(str(w) for w in words if w is not None and w != '')
        if len(self._lines) >= self._limit or len(line) > 1024 or _INVALID_BLOCK.search(line):
            raise ValueError('post hook output exceeds block/ASCII/1024byte limit')
        self._lines.append(line)
        # Plane selection is modal (G17/G18/G19, modal group 2: LinuxCNC G-code
        # reference, "Modal Groups"; FANUC and Haas "plane selection"): a block
        # that is a plane code alone makes that plane the active one, whichever
        # hook wrote it, so select_plane writes a code only for a change.
        plane = self._plane_codes().get(line)
        if plane is not None:
            self._plane = plane

    def _plane_codes(self):
        codes = self.__dict__.get('_plane_code_map')
        if codes is None:
            codes = self._plane_code_map = {
                c.code: c.effect[6:]
                for c in self.machine.dialect.commands
                if c.effect in ('plane_xy', 'plane_xz', 'plane_yz')
            }
        return codes

    def select_plane(self, plane):
        """Write the plane's code unless that plane is already active.

        The plane stays selected until another plane code (modal group 2), so a
        code per arc would be a redundant block. The decoder keeps its own
        plane from the blocks it reads and decodes every arc in it: an omitted
        code that was needed gives an arc that differs from the plan, and the
        program is refused."""
        if getattr(self, '_plane', None) != plane:
            self.emit(self.machine.dialect.code('plane_' + plane))
            self._plane = plane

    def number(self, value, *, dimensional=True):
        if not math.isfinite(value) or abs(value) > 1e6:
            raise ValueError('invalid post number')
        value = value / (25.4 if dimensional and self.machine.output_units == 'inch' else 1)
        result = f'{value:.{self.machine.decimals}f}'.rstrip('0').rstrip('.')
        return '0' if result in ('', '-0') else result

    def word(self, address, value, *, dimensional=True):
        return address + self.number(value, dimensional=dimensional)

    def words(self, addresses, values, *, dimensional=True):
        """Batch the standard numeric helper; ordinary number/word overrides win."""
        d = self.machine.dialect
        if d.x_diameter and dimensional and d.axes[0] in addresses:
            values = [2 * v if a == d.axes[0] else v for a, v in zip(addresses, values)]
        if (
            getattr(self.number, '__func__', None) is PostProcessor.number
            and getattr(self.word, '__func__', None) is PostProcessor.word
        ):
            unit = 25.4 if dimensional and self.machine.output_units == 'inch' else 1
            return native.format_post_words(''.join(addresses), values, unit, self.machine.decimals)
        return [self.word(a, v, dimensional=dimensional) for a, v in zip(addresses, values)]

    def lead_word(self, address, lead):
        """The thread lead word: at ``Machine.thread_lead_decimals`` where
        the machine declares them (a control that reads the lead finer than
        its axis words), else as ``words`` writes every word. Either way it
        is written by the post's own ``words`` (a post's decimal point or
        other word form applies to it as to every word), at those decimals,
        as the Rust post writes it."""
        m = self.machine
        if m.thread_lead_decimals is None:
            return self.words((address,), (lead,))[0]
        # The post's words at the lead's decimals: a copy of the machine
        # with that precision, for this one word.
        lead_machine = copy(m)
        object.__setattr__(lead_machine, 'decimals', m.thread_lead_decimals)
        self.machine = lead_machine
        try:
            return self.words((address,), (lead,))[0]
        finally:
            self.machine = m

    def modal(self, group, word):
        """Return a word only when changed. Decoder independently checks omissions."""
        if self._modal.get(group) == word:
            return None
        self._modal[group] = word
        return word

    def comment(self, text):
        self.emit('; ' + text)

    def on_begin(self, program):
        raise NotImplementedError

    def on_work_offset(self, event):
        raise NotImplementedError

    def on_tool_change(self, event):
        raise NotImplementedError

    def on_spindle(self, event):
        raise NotImplementedError

    def on_coolant(self, event):
        raise NotImplementedError

    def on_stop(self, event):
        raise NotImplementedError

    def on_dwell(self, event):
        raise NotImplementedError

    def on_cycle(self, event):
        """Write nothing: the hole's moves follow as explicit blocks."""
        return []

    def on_cutter_compensation(self, event):
        raise NotImplementedError

    def on_spindle_orient(self, event):
        raise NotImplementedError

    def on_beam(self, event):
        raise NotImplementedError

    def on_beam_mark(self, event):
        raise NotImplementedError

    def on_beam_start(self, event):
        """The beam fired in open material (an edge start: ThermalCut's
        ``edge_starts``). A post writes it only with a code its controller
        documents for firing without a touch-off or a pierce height; there
        is no general one, so the default refuses."""
        raise ValueError(
            'this post declares no start in open material (an edge start needs a controller code that fires '
            'without touching off the sheet and without a pierce height); plan without edge_starts, or post '
            'with a post whose machine declares one'
        )

    def on_height_control(self, event):
        raise NotImplementedError

    def on_surface_speed(self, event):
        raise NotImplementedError

    def on_feed_per_rev(self, event):
        raise NotImplementedError

    def on_probe(self, event):
        raise ValueError('this post writes no probing cycles')

    def on_motion(self, motion):
        raise NotImplementedError

    def on_finish(self):
        raise NotImplementedError

    def _call(self, name, *args, limit=8):
        self._lines = []
        self._limit = limit
        covered = getattr(self, '_covered', 0)
        if covered and getattr(self, '_covered_probe', False):
            # A written probing cycle carries all its moves.
            if name != 'on_motion':
                raise ValueError('a probing cycle covers only its own moves')
            self._covered = covered - 1
            if not self._covered:
                self._covered_probe = False
            return []
        if name == 'on_probe':
            self._limit = limit = 1024
        if covered:
            # A written canned cycle carries the moves and dwell of its hole.
            if name not in ('on_motion', 'on_dwell', 'on_spindle', 'on_spindle_orient'):
                raise ValueError('a canned cycle covers only the moves, dwell and spindle stop/restart of its hole')
            edge = self.machine.dialect.oriented_edge_deg
            if name == 'on_spindle_orient' and abs((args[0].edge_angle_deg - edge + 180) % 360 - 180) > 1e-9:
                raise ValueError(
                    f'the operation\'s fine-bore edge_angle_deg {args[0].edge_angle_deg} differs '
                    f'from this machine\'s oriented_edge_deg {edge}'
                )
            self._covered = covered - 1
            return []
        if getattr(self, '_cycle_open', False) and name != 'on_cycle':
            self.emit(self.machine.dialect.code('cycles_off'))
            self._cycle_open = False
        if name == 'on_tool_change':
            # The active tool's table entry (its D register), for any post.
            e = args[0]
            self._tool_setting = next(
                (
                    t
                    for t in self.machine.tools
                    if t.tool == e.tool and t.number == e.number and t.length_register == e.length_register
                ),
                None,
            )
        returned = getattr(self, name)(*args)
        if returned is not None:
            if isinstance(returned, str):
                self.emit(returned)
            else:
                for line in islice(iter(returned), limit + 1):
                    self.emit(line)
        self._track_placed(name)
        if (
            not self._lines
            and name != 'on_cycle'
            and not (
                name == 'on_cutter_compensation'
                and (
                    self.machine.dialect.compensation_with_move
                    or getattr(self.machine, 'compensation_unwritten', False)
                )
            )
        ):
            raise ValueError(f'{name} emitted no blocks')
        return self._lines[:]

    def _track_placed(self, name, held=()):
        """Which axes are still where the controller placed them after the
        blocks the hook ``name`` wrote (``self._lines``).

        At the program start the controller holds every axis where it is
        (the header moves none: PostEngine refuses one that does). A tool
        change whose declared mode moves axes to machine positions places
        those axes again, at its change block (as does a lathe's change
        that only applies a new offset: no block has commanded the axes in
        the new tool's coordinates). Any block that names an axis
        word commands that axis to a work position, through the
        controller's actual work offset, so the axis leaves that state,
        except a block the decoder read as moving no axis (``held``, one
        flag per block: ``GCodeDecoder.hold_axes``), whose axis letters are
        parameters. A probing cycle's macros move axes their blocks need not
        name: it leaves every axis commanded."""
        if name == 'on_begin':
            self._placed = (True, True, True)
            return
        if name == 'on_probe':
            self._placed = (False, False, False)
            return
        d = self.machine.dialect
        placed = list(getattr(self, '_placed', (False, False, False)))
        places = _TOOL_CHANGE_PLACES.get(self.machine.tool_change_position_mode, ())
        for k, line in enumerate(self._lines):
            if k < len(held) and held[k]:
                continue
            if name == 'on_tool_change' and _changes_tool(line, d):
                for i in places:
                    placed[i] = True
            for i, written in enumerate(_axis_words(line, d)):
                if written:
                    placed[i] = False
        self._placed = tuple(placed)

    def _hold_placed(self, name, before, held):
        """After the decoder read the blocks the last hook ``name`` wrote:
        track them again from ``before`` (the state before that hook),
        leaving out the blocks it held, as the machine check does."""
        if any(held):
            self._placed = before
            self._track_placed(name, held)


class GCodePost(PostProcessor):
    """Default formatter using the machine's declared dialect; normal Python."""

    version = '2'

    def _lathe(self):
        """Whether the machine is a lathe: its dialect writes X as a diameter,
        changes tools with lathe T words, or declares a lathe X mode (LinuxCNC
        G7/G8)."""
        d = self.machine.dialect
        return bool(
            d.x_diameter
            or d.tool_change == 'lathe_t'
            or any(c.effect in ('lathe_diameter_mode', 'lathe_radius_mode') for c in d.commands)
        )

    def on_begin(self, program):
        self.geometry_tolerance_mm = program.tolerance_mm
        d = self.machine.dialect
        for optional in ('language_native', 'compression_off'):
            if any(c.effect == optional for c in d.commands):
                self.emit(d.code(optional))
        mode = 'lathe_diameter_mode' if d.x_diameter else 'lathe_radius_mode'
        if any(c.effect == mode for c in d.commands):
            self.emit(d.code(mode))
        # The machine's first plane (G18 on a lathe).
        plane = 'plane_xy' if 'xy' in self.machine.planes else 'plane_' + self.machine.planes[0]
        for effect in (
            'units_mm' if self.machine.output_units == 'mm' else 'units_inch',
            'absolute',
            'center_incremental',
            plane,
            'feed_per_minute',
            'rpm_mode',
            'radius_off',
            'length_off',
            'cycles_off',
            'frame_reset',
            'exact_stop',
            'spindle_off',
            'coolant_off',
        ):
            if effect not in d.fixed_modes:
                self.emit(d.code(effect))
        # Explicitly stopped above, or the dialect declares it the controller's
        # startup mode. Tracked so later output omits only provably redundant codes.
        self._spindle_on = False
        self._coolant_mode = 'off'
        # Cutter radii (a probe's stylus ball): probing cycles are laid out from them.
        self._radii = _tool_radii(program.tools)

    def on_work_offset(self, event):
        self._work_offset = event.number
        self.emit(self.machine.dialect.work_offsets[event.number - 1])

    def on_probe(self, event):
        """A probing cycle as the dialect's probing blocks: LinuxCNC G38.x
        ('g38') or Renishaw Inspection Plus macro calls ('inspection_plus').
        The blocks carry every move the cycle covers."""
        back_end = self.machine.dialect.probing
        if back_end is None:
            raise ValueError(
                "this machine's dialect declares no probing back end: GCodeDialect(probing='g38') for "
                "LinuxCNC G38.x or probing='inspection_plus' for Renishaw Inspection Plus macros"
            )
        setting = getattr(self, '_tool_setting', None)
        if setting is None or not hasattr(self, '_radii'):
            raise ValueError('a probing cycle needs an active tool from the machine table')
        cycle = _plain_value(event.cycle)
        radius = self._radii[setting.tool]
        start, legs = native.probe_legs(_json(cycle), radius)
        position = getattr(self, 'position_mm', None)
        if position is None or max(abs(a - b) for a, b in zip(position, start)) > self.machine.tolerance_mm:
            raise ValueError(f'a probing cycle starts at {tuple(start)}, not at {position}')
        writer = self._probe_g38 if back_end == 'g38' else self._probe_inspection_plus
        lines = writer(cycle, legs, radius, tuple(position))
        self._covered = event.covers
        self._covered_probe = True
        return lines

    def _changed(self, position, end):
        d = self.machine.dialect
        axes = [i for i in range(3) if end[i] != position[i]]
        if not axes:
            raise ValueError('a probing move has zero length')
        return self.words([d.axes[i] for i in axes], [end[i] for i in axes])

    def _probe_g38(self, cycle, legs, radius, position):
        """LinuxCNC 2.9 (docs/src/gcode/g-code.adoc G38.n, G10 L1/L2/L10;
        overview.adoc numbered parameters). Protected moves: G38.3, then
        abort if #5070 = 1 (tripped). Measuring moves: G38.2 to search_mm
        beyond the expected contact, which errors if nothing is touched; the
        error of each touch is #506x minus the expected tip coordinate."""
        d = self.machine.dialect
        out = []
        search = cycle['search_mm']
        touches = []
        pos = position
        i = 0
        while i < len(legs):
            kind, end, feed = legs[i]
            if kind == 'probe_position':
                label = getattr(self, '_probe_label', 100)
                self._probe_label = label + 1
                out += [
                    ' '.join(['G38.3', *self._changed(pos, end), *self.words([d.feed_word], [feed])]),
                    f'O{label} IF [#5070 NE 0]',
                    '(ABORT, camlib: protected probe move obstructed)',
                    f'O{label} ENDIF',
                ]
            elif kind == 'probe_measure':
                touch_kind, contact, touch_feed = legs[i + 1]
                if touch_kind != 'probe_touch' or touch_feed != feed:
                    raise ValueError('a measuring move continues into its touch')
                axis = next(k for k in range(3) if contact[k] != pos[k])
                direction = 1 if contact[axis] > pos[axis] else -1
                target = contact[axis] + direction * search
                touches.append(axis)
                out += [
                    ' '.join(['G38.2', *self.words([d.axes[axis]], [target]), *self.words([d.feed_word], [feed])]),
                    f'#<probe{len(touches)}> = [#{5061 + axis} {"+" if contact[axis] < 0 else "-"} '
                    f'{self.number(abs(contact[axis]))}]',
                ]
                end = contact
                i += 1
            elif kind == 'probe_return':
                out.append(' '.join(['G1', *self._changed(pos, end), *self.words([d.feed_word], [feed])]))
            elif kind == 'rapid':
                out.append(' '.join(['G0', *self._changed(pos, end)]))
            else:
                raise ValueError(f'unexpected probing move {kind}')
            pos = end
            i += 1
        result = cycle['result']
        if result['kind'] == 'work_offset':
            active = getattr(self, '_work_offset', None)
            if active is None:
                raise ValueError('probing a work offset needs the active work offset selected first')
            words = []
            for axis in range(3):
                used = [k + 1 for k, a in enumerate(touches) if a == axis]
                if not used:
                    continue
                if len(used) == 1:
                    error = f'#<probe{used[0]}>'
                elif len(used) == 2:
                    error = f'[#<probe{used[0]}> + #<probe{used[1]}>] / 2'
                else:
                    raise ValueError('at most two touches along one axis')
                words.append(f'{d.axes[axis]}[#{5201 + 20 * active + axis} + {error}]')
            out.append(' '.join(['G10 L2', f'P{result["number"]}', *words]))
        elif result['kind'] == 'tool_length':
            register = result['register']
            out += [
                f'G10 L10 P{register} {d.axes[2]}[#5422 - #<probe1>]',
                f'{d.code("length_on")} {d.length_word}{register}',
            ]
        else:
            out.append(f'G10 L1 P{result["register"]} R[{self.number(radius)} + [#<probe1> - #<probe2>] / 2]')
        return out

    def _macro(self, value):
        """A G65 argument with its decimal point, as the Inspection Plus
        examples write them (H-2000-6031: "G65P9814D50.Z-10.S2.R10.")."""
        text = self.number(value)
        return text if '.' in text else text + '.'

    def _probe_inspection_plus(self, cycle, legs, radius, position):
        """Renishaw Inspection Plus (H-2000-6031 chapters 5 and 7). O9810
        protected positioning (X Y Z F), O9811 single surface (X, Y or Z: the
        surface position), O9812 pocket (X or Y: its width), O9814 bore (D),
        O9815 inside corner (X Y: the corner), each with S (work offset
        S1..S6 = G54..G59; "New work offset = active work offset + error")
        and Q (overtravel: the search beyond the expected position)."""
        d = self.machine.dialect
        feature = cycle['feature']
        name = feature['kind']
        calls = {'surface': 1, 'outside_corner': 1, 'inside_corner': 2, 'bore': 4, 'pocket': 2}
        if name not in calls:
            raise ValueError(
                f'{name} probing is not modelled for the Inspection Plus macros: their moves around a boss or web '
                '(O9814/O9812 with Z and R) and their tool setting cycles are not taken from a source here; '
                'post it with probing="g38" or split it into single surfaces'
            )
        number = cycle['result']['number']
        if not 1 <= number <= 6:
            raise ValueError('Inspection Plus S1..S6 correct G54..G59; this cycle corrects another work offset')
        fast = d.probe_fast_feed_mm_min
        z_surface = name == 'surface' and feature['axis'] == 'z'
        measure, back = 0.6 * fast, (0.6 if z_surface else 1) * fast
        tolerance = self.machine.feed_tolerance_mm_min
        if (
            abs(cycle['measure_feed_mm_min'] - measure) > tolerance
            or abs(cycle['return_feed_mm_min'] - back) > tolerance
        ):
            raise ValueError(
                f'Inspection Plus measures at 0.6 x the fast feed #119 ({measure:g} mm/min) and moves back at '
                f'{back:g} mm/min (#119{" x 0.6 in Z" if z_surface else " in XY"}): set measure_feed_mm_min and '
                'return_feed_mm_min to those'
            )
        tail = f'S{number}. Q{self._macro(cycle["search_mm"])}'
        out = ['G65 P9832'] if d.probe_switching else []
        pos = position
        i = 0
        while i < len(legs):
            kind, end, feed = legs[i]
            if kind == 'probe_position':
                out.append(
                    ' '.join(
                        [
                            'G65 P9810',
                            *(d.axes[k] + self._macro(end[k]) for k in range(3) if end[k] != pos[k]),
                            d.feed_word + self._macro(feed),
                        ]
                    )
                )
                pos = end
                i += 1
                continue
            if kind != 'probe_measure':
                raise ValueError(f'unexpected probing move {kind}')
            count = calls[name]
            group = legs[i : i + 3 * count]
            if [g[0] for g in group] != ['probe_measure', 'probe_touch', 'probe_return'] * count:
                raise ValueError('an Inspection Plus call covers whole touches')
            axis = next(k for k in range(3) if group[1][1][k] != pos[k])
            if name == 'surface':
                call = f'G65 P9811 {d.axes[axis]}{self._macro(feature["surface_mm"])}'
            elif name == 'outside_corner':
                call = f'G65 P9811 {d.axes[axis]}{self._macro(feature["corner_mm"][axis])}'
            elif name == 'inside_corner':
                x, y = feature['corner_mm']
                call = f'G65 P9815 {d.axes[0]}{self._macro(x)} {d.axes[1]}{self._macro(y)}'
            elif name == 'bore':
                call = f'G65 P9814 D{self._macro(feature["diameter_mm"])}'
            else:
                a = {'x': 0, 'y': 1}[feature['axis']]
                call = f'G65 P9812 {d.axes[a]}{self._macro(feature["width_mm"])}'
            out.append(f'{call} {tail}')
            pos = group[-1][1]
            i += 3 * count
        if d.probe_switching:
            out.append('G65 P9833')
        return out

    def on_tool_change(self, event):
        d = self.machine.dialect
        if d.tool_change == 'lathe_t':
            if not (1 <= event.number <= 99 and 1 <= event.length_register <= 99):
                raise ValueError('T<nn><oo> needs a tool and an offset number of 1..99')
            self.emit(f'{d.tool_word}{event.number:02d}{event.length_register:02d}')
            if getattr(self.machine, 'tool_change_tip_within_mm', None) is not None and getattr(
                self, '_lathe_tool_mounted', False
            ):
                # The T word moved no axis and the new tool's point is known
                # only to be within the machine's stated bound of where the
                # old one's was (#421): regroup. One rapid of X and Z to
                # where the plan starts this tool (the start position), both
                # words written whatever the last block said: nothing has
                # commanded either axis under the new offset. Each axis runs
                # there at its own rate; the tool was checked over the whole
                # box that holds every such path. (The program's first tool
                # is the one mounted at the start: nothing to regroup.)
                p = event.position_after_mm
                self.emit(d.code('rapid'), *self.words((d.axes[0], d.axes[2]), (p[0], p[2])))
            self._lathe_tool_mounted = True
            return
        self.emit(d.tool_word + str(event.number))
        if d.tool_change == 'm6':
            self.emit(d.code('tool_change'))
        if d.length_activation == 'explicit':
            self.emit(d.code('length_on'), d.length_word + str(event.length_register))
        else:
            self.emit(d.length_word + str(event.length_register))

    def on_spindle(self, event):
        d = self.machine.dialect
        if event.rpm != 0 and getattr(self, '_css', False):
            # Out of constant surface speed first: S is an rpm again.
            self.emit(d.code('rpm_mode'))
            self._css = False
        self.emit(
            d.code('spindle_off') if event.rpm == 0 else d.code('spindle_' + event.direction),
            None if event.rpm == 0 else self.word(d.speed_word, event.rpm, dimensional=False),
        )
        self._spindle_on = event.rpm != 0
        self._beam_on = False
        self._rpm = event.rpm
        if event.rpm != 0:
            self._spindle_direction = event.direction

    def on_coolant(self, event):
        # As commercial posts do: M9 to stop, or before switching between two
        # different active modes; a mode is switched on directly from off.
        d = self.machine.dialect
        current = getattr(self, '_coolant_mode', None)
        if event.mode == 'off' or current not in ('off', event.mode):
            self.emit(d.code('coolant_off'))
        if event.mode != 'off':
            self.emit(d.code(event.mode))
        self._coolant_mode = event.mode

    def on_stop(self, event):
        self.emit(self.machine.dialect.code('optional_stop' if event.optional else 'stop'))

    def on_cutter_compensation(self, event):
        """G41/G42 with the active tool's D register (its wear), or G40.

        With an amount (ThermalCut(compensation="control")): G41/G42 and the
        dialect's compensation_amount_word with the amount in output units,
        on a block of its own (WinCNC ``G41 O#``; ShopSabre's own plasma post
        writes it so, then the straight lead-in). On a machine whose
        controller applies the amount from its own setup
        (``compensation_unwritten``), nothing is written for either change."""
        d = self.machine.dialect
        unwritten = getattr(self.machine, 'compensation_unwritten', False)
        if event.side != 'off' and getattr(event, 'amount_mm', None) is not None:
            self._control_compensation = True
            if unwritten:
                return
            if d.compensation_amount_word is None:
                raise ValueError(
                    'this controller declares no compensation amount word (GCodeDialect.compensation_amount_word, '
                    'WinCNC: G41 O#): compensation="control", where the controller applies the whole kerf, cannot '
                    'be written for it; plan with compensation="computer"'
                )
            code = d.code('radius_left' if event.side == 'left' else 'radius_right')
            self.emit(code, *self.words((d.compensation_amount_word,), (event.amount_mm,)))
            return
        if event.side == 'off' and getattr(self, '_control_compensation', False):
            self._control_compensation = False
            if unwritten:
                return
            self.emit(d.code('radius_off'))
            return
        if unwritten:
            raise ValueError(
                "this machine's controller applies the kerf from its own setup: it takes no wear compensation "
                'from the program'
            )
        if event.side == 'off':
            if d.compensation_with_move:
                self._pending_compensation = (d.code('radius_off'),)
            else:
                self.emit(d.code('radius_off'))
            return
        code = d.code('radius_left' if event.side == 'left' else 'radius_right')
        if not d.compensation_register:
            words = (code,)
        else:
            if not d.compensation_word_free():
                raise ValueError(
                    f'this dialect uses {d.compensation_word} for another word: '
                    'it cannot write cutter compensation registers'
                )
            tool = getattr(self, '_tool_setting', None)
            if tool is None or tool.diameter_register is None:
                raise ValueError(
                    'cutter compensation needs the tool\'s D register: declare '
                    'ToolSetting(diameter_register=...) holding its wear'
                )
            words = (code, d.compensation_word + str(tool.diameter_register))
        # With the move: written by on_motion in the next (straight XY) block.
        if d.compensation_with_move:
            self._pending_compensation = words
        else:
            self.emit(*words)

    def on_beam(self, event):
        """Beam on with its power as S (the dialect's beam_s_max at 100%), or
        off (M5)."""
        d = self.machine.dialect
        if d.beam_s_max is None:
            raise ValueError('this dialect declares no beam (beam_s_max): it cannot post plasma or laser cutting')
        if event.power_percent == 0:
            self.emit(d.code('spindle_off'))
            self._spindle_on = False
            self._beam_on = False
            return
        # After marking (or at the program's first cut) the cutting process
        # is stated before the beam fires.
        if d.beam_mark == 'mode' and getattr(self, '_beam_marking', None) is not False:
            self.emit(d.code('cut_mode'))
            self._beam_marking = False
        self.emit(
            d.code(d.beam_effect), self.word(d.speed_word, event.power_percent * d.beam_s_max / 100, dimensional=False)
        )
        self._spindle_on = True
        self._beam_on = True

    def on_beam_mark(self, event):
        """Marking beam on, as the dialect declares the machine marks
        (beam_mark): the beam word at the marking power, after the
        controller's marking process code where it has one."""
        d = self.machine.dialect
        if d.beam_s_max is None:
            raise ValueError('this dialect declares no beam (beam_s_max): it cannot post plasma or laser cutting')
        if d.beam_mark is None:
            raise ValueError(
                'this dialect declares no beam marking (beam_mark): declare how the machine marks '
                "('power', or 'mode' with its mark_mode and cut_mode codes)"
            )
        if d.beam_mark == 'mode' and getattr(self, '_beam_marking', None) is not True:
            self.emit(d.code('mark_mode'))
            self._beam_marking = True
        self.emit(
            d.code(d.beam_effect), self.word(d.speed_word, event.power_percent * d.beam_s_max / 100, dimensional=False)
        )
        self._spindle_on = True
        self._beam_on = True

    def on_height_control(self, event):
        d = self.machine.dialect
        effect = 'height_control_on' if event.on else 'height_control_off'
        if not any(c.effect == effect for c in d.commands):
            raise ValueError('this dialect declares no torch height control (height_control_on/off)')
        self.emit(d.code(effect), *((d.height_control_word,) if d.height_control_word else ()))

    def on_surface_speed(self, event):
        """G96 S<surface speed> with M3/M4 (m/min; ft/min in inch output), its
        rpm limit as G50 S in the block before (css_limit) or the
        css_limit_word in the G96 block (LinuxCNC G96 D)."""
        d = self.machine.dialect
        commands = {c.effect for c in d.commands}
        if 'css_on' not in commands:
            raise ValueError('this dialect declares no constant surface speed (css_on, e.g. G96)')
        speed = event.m_min / (0.3048 if self.machine.output_units == 'inch' else 1)
        limit = self.word(d.css_limit_word or d.speed_word, event.max_rpm, dimensional=False)
        if 'css_limit' in commands:
            self.emit(d.code('css_limit'), limit)
        self.emit(
            d.code('css_on'),
            *(() if 'css_limit' in commands else (limit,)),
            self.word(d.speed_word, speed, dimensional=False),
            d.code('spindle_' + event.direction),
        )
        self._spindle_on = True
        self._beam_on = False
        self._css = True
        self._rpm = event.max_rpm
        self._spindle_direction = event.direction

    def on_feed_per_rev(self, event):
        """G95 F<feed per revolution>, or G94 back to feeds per minute. The
        written F must keep the feed within the machine's feed tolerance at
        its top spindle speed."""
        d = self.machine.dialect
        m = self.machine
        if event.mm_rev == 0:
            self.emit(d.code('feed_per_minute'))
            self._feed_rev = None
            return
        if not any(c.effect == 'feed_per_rev' for c in d.commands):
            raise ValueError('this dialect declares no feed per revolution (feed_per_rev, e.g. G95)')
        if m.schedule_post_feeds:
            raise ValueError('feeds per revolution are not rescheduled per minute: post without schedule_post_feeds')
        word = self.word(d.feed_word, event.mm_rev)
        written = float(word[len(d.feed_word) :]) * (25.4 if m.output_units == 'inch' else 1)
        if abs(written - event.mm_rev) > m.feed_tolerance_mm_min / max(m.max_spindle_rpm, 1):
            raise ValueError(
                f'feed per revolution {event.mm_rev} mm is written {word}: not within the feed '
                f'tolerance at {m.max_spindle_rpm} rpm; use a feed representable at '
                f'{m.decimals} decimals ({m.output_units}): the nearest is {round(written, 9)!r} mm'
            )
        self.emit(d.code('feed_per_rev'), word)
        self._feed_rev = event.mm_rev

    def on_spindle_orient(self, event):
        """M19: the machine's oriented stop must leave the edge where the
        operation planned its shifts."""
        d = self.machine.dialect
        if not any(c.effect == 'spindle_orient' for c in d.commands) or d.oriented_edge_deg is None:
            raise ValueError(
                'this dialect declares no oriented spindle stop (spindle_orient, '
                'oriented_edge_deg): fine boring cannot be posted'
            )
        if abs((event.edge_angle_deg - d.oriented_edge_deg + 180) % 360 - 180) > 1e-9:
            raise ValueError(
                f'the operation\'s fine-bore edge_angle_deg {event.edge_angle_deg} differs from '
                f'this machine\'s oriented_edge_deg {d.oriented_edge_deg}'
            )
        self.emit(d.code('spindle_orient'))
        self._spindle_on = False
        self._beam_on = False

    def on_dwell(self, event):
        d = self.machine.dialect
        if getattr(self, '_beam_on', False) and d.beam_effect == 'spindle_ccw':
            op = getattr(self, '_operation', None)
            raise ValueError((f'{op}: ' if op else '') + _dark_dwell(d, event.seconds))
        self.emit(d.code('dwell'), d.dwell_word + self._dwell_value(event.seconds, milliseconds=False))

    def on_cycle(self, event):
        """One cycle block per hole (declared G98/G99 return), or nothing when the dialect
        declares no code for this cycle: the moves then follow explicitly."""
        d = self.machine.dialect
        effect = _DRILL_CYCLES[event.cycle]
        if getattr(self, '_feed_rev', None):
            raise ValueError('canned cycles are written with feeds per minute: return to G94 first')
        # A cycle needs its own code, G98 return and G80 cancel.
        return_effect = 'cycle_return_r' if event.return_to_r else 'cycle_return_initial'
        if not {effect, return_effect, 'cycles_off'} <= {c.effect for c in d.commands}:
            return []
        for kind, source, machine, name in (
            ('peck', event.reentry_mm, d.peck_reentry_mm, 'reentry_clearance_mm'),
            ('chip_break', event.lift_mm, d.chip_break_lift_mm, 'chip_break_lift_mm'),
        ):
            if event.cycle == kind and abs(source - machine) > 1e-9:
                raise ValueError(
                    f'the operation {name} {source} mm differs from this controller\'s '
                    f'{d.code(effect)} return amount {machine} mm: set {name}={machine}'
                )
        self.cycle_plane()
        if (
            not event.return_to_r
            and getattr(self, '_cycle_open', False)
            and getattr(self, '_cycle_initial', None) != event.initial_z_mm
        ):
            # FANUC keeps the initial level from where the cycle mode began.
            self.emit(d.code('cycles_off'))
            self._cycle_open = False
        if not getattr(self, '_cycle_open', False):
            self._cycle_initial = event.initial_z_mm
        if word := self.modal('cycle_return', d.code(return_effect)):
            self.emit(word)
        addresses = [d.axes[0], d.axes[1], d.axes[2], 'R']
        values = [*event.center_mm, event.z_mm, event.r_mm]
        words = self.words(addresses, values)
        for q in (event.peck_mm, event.shift_mm):
            if q is not None:
                q = self.word('Q', q)
                # Always with a decimal point: no control reads it as an increment count.
                words.append(q if '.' in q else q + '.')
        if event.dwell_s is not None:
            words.append(self.cycle_dwell(event.dwell_s))
        words.extend(self.words((d.feed_word,), (event.feed_mm_min,)))
        self.emit(d.code(effect), *words)
        self._cycle_open = True
        self._covered = event.covers

    def cycle_plane(self):
        """Canned cycles (G73-G89, G84/G74) drill along the plane's normal: in
        G18 LinuxCNC drills along Y ("performed with respect to the
        currently-selected plane", LinuxCNC G-code reference, Canned Cycles).
        camlib's cycles drill along Z, so G17 is selected first (#183)."""
        if 'xy' in self.machine.planes:
            self.select_plane('xy')

    def cycle_dwell(self, seconds):
        return 'P' + self._dwell_value(seconds, milliseconds=self.machine.dialect.cycle_dwell_unit == 'ms')

    def _dwell_value(self, seconds, *, milliseconds):
        d = self.machine.dialect
        op = getattr(self, '_operation', None)
        prefix = f'{op}: ' if op else ''
        if d.dwell_max_s is None:
            raise ValueError(
                f'{prefix}dwell {seconds} s cannot be written: '
                'the dialect declares no dwell range (GCodeDialect.dwell_max_s)'
                "; declare the controller's longest dwell, from its manual, as GCodeDialect.dwell_max_s "
                '(camlib assumes none for any controller)'
            )
        step = 0.001 if milliseconds else d.dwell_resolution_s
        outside = (
            f'{prefix}dwell {seconds} s is outside the controller range {step}..{d.dwell_max_s} s '
            '(GCodeDialect.dwell_resolution_s, GCodeDialect.dwell_max_s)'
        )
        if not math.isfinite(seconds) or seconds <= 0 or seconds > d.dwell_max_s:
            raise ValueError(outside)
        # Multiply decimal ticks exactly (17 significant digits in the
        # resolution and at most 16 in the tick count). Compare the word as
        # the decoder reads it, including at a tick or the controller maximum.
        with localcontext() as ctx:
            ctx.prec = 34
            resolution = Decimal(str(step))
            ticks = math.floor(seconds / step)
            while ticks > 1 and float((ticks - 1) * resolution) >= seconds:
                ticks -= 1
            while ticks <= 1 << 53:
                duration = ticks * resolution
                written = float(duration)
                if written > d.dwell_max_s:
                    break
                if written >= seconds:
                    if milliseconds:
                        return str(ticks)
                    text = format(duration, 'f')
                    return text.rstrip('0') if '.' in text else text + '.'
                ticks += 1
        raise ValueError(outside)

    def on_motion(self, motion):
        d = self.machine.dialect
        c = motion.curve
        if motion.kind == 'tap':
            return self.tap(motion)
        if motion.kind == 'thread':
            # The lead (feed per spindle revolution), not a feed.
            if not any(x.effect == 'thread_synchronized' for x in d.commands):
                raise ValueError('this dialect declares no spindle-synchronized threading (thread_synchronized)')
            rpm = getattr(self, '_rpm', 0)
            if not rpm or isinstance(c, Arc):
                raise ValueError('threading needs a running spindle and a straight move')
            addresses = [d.axes[0], d.axes[2]]
            values = [c.end[0], c.end[2]]
            # The lead as written must be the thread's within the feed
            # tolerance (#469: a 2 mm lead at 4 decimals in inches is
            # F0.0787, 1.99898 mm, and was refused only when the program
            # was read back, as a motion that "differs").
            # A control may read the lead finer than its axis words
            # (Machine.thread_lead_decimals: FANUC's G32 F to 6 inch
            # decimals at IS-B).
            m = self.machine
            lead = motion.feed_mm_min / rpm
            word = self.lead_word(d.thread_lead_word, lead)
            written = float(word[len(d.thread_lead_word) :]) * (25.4 if m.output_units == 'inch' else 1)
            if abs(written - lead) > m.feed_tolerance_mm_min / rpm:
                decimals = m.decimals if m.thread_lead_decimals is None else m.thread_lead_decimals
                raise ValueError(
                    f'thread lead {round(lead, 9)!r} mm is written {word}: not within the feed '
                    f'tolerance at {rpm} rpm; the lead word is written at {decimals} decimals '
                    f'({m.output_units}): the nearest is {round(written, 9)!r} mm, a thread of another lead. '
                    'If the control reads the lead to more decimals than that, declare them '
                    "(Machine.thread_lead_decimals, from the control's manual)"
                )
            self.emit(d.code('thread_synchronized'), *self.words(addresses, values), word)
            return
        if isinstance(c, Arc):
            self.select_plane(c.plane)
            effect = 'arc_ccw' if c.sweep_rad > 0 else 'arc_cw'
        else:
            effect = 'rapid' if motion.kind in ('rapid', 'shift') and motion.feed_mm_min is None else 'linear'
        axes = (0, 1, 2)
        if self._lathe():
            # A lathe has no Y axis: its program has no Y words (rule 5 of
            # AGENTS.md: only what the controller needs; LinuxCNC's lathe
            # programs, like FANUC's and Centroid's, are written in X and Z).
            if c.start[1] != 0 or c.end[1] != 0:
                raise ValueError('a lathe has no Y axis: every move stays at y = 0')
            if isinstance(c, Arc) and c.plane != 'xz':
                raise ValueError('a lathe has no Y axis: its arcs are in the XZ plane (G18)')
            axes = (0, 2)
        if isinstance(c, Arc):
            u, v, ax = {'xy': (0, 1, 2), 'xz': (2, 0, 1), 'yz': (1, 2, 0)}[c.plane]
            axes = (0, 1, 2) if isinstance(c, Helix) else tuple(i for i in axes if i != ax)
        addresses = [d.axes[i] for i in axes]
        values = [c.end[i] for i in axes]
        position = getattr(self, 'position_mm', None)
        # Vertical in the plan: this motion, or the source it was lowered from
        # (a lowered segment starts at the actual decoded position).
        source = getattr(getattr(self, 'source_event', None), 'curve', None)
        vertical = (c.start[0] == c.end[0] and c.start[1] == c.end[1]) or (
            isinstance(source, Line) and source.start[0] == source.end[0] and source.start[1] == source.end[1]
        )
        if (
            not isinstance(c, Arc)
            and position is not None
            and vertical
            and math.hypot(position[0] - c.end[0], position[1] - c.end[1])
            + 0.5 * (25.4 if self.machine.output_units == 'inch' else 1) * 10**-self.machine.decimals
            <= self.machine.tolerance_mm
        ):
            # A straight vertical move keeps the controller's current XY (an
            # arc's representable end may differ by a few words): writing the
            # source XY would add a sideways step to a move leaving the surface
            # it touches. Kept whenever the block stays within tolerance_mm of
            # the source, its XY offset plus half a word of Z rounding; the
            # decoded block is still checked against the source.
            values = [position[i] if i < 2 else c.end[i] for i in axes]
        placed = getattr(self, '_placed', (False, False, False))
        if (
            not isinstance(c, Arc)
            and position is not None
            and any(placed)
            and not getattr(self, '_pending_compensation', None)
        ):
            # An axis the controller placed itself (the start pose, a tool
            # change's machine position) that this move keeps gets no word:
            # a word, even of the same value, commands the axis to that work
            # position through the controller's actual work offset, so it
            # would move by the offset's error (at a travel limit, beyond
            # it). The decoders read an absent word as the current position
            # (rule 5 of AGENTS.md: only what the controller needs).
            # A block left with no axis word is no move: it is written whole,
            # as a bare G0 is no motion block to the decoders.
            kept = [k for k, i in enumerate(axes) if not (placed[i] and values[k] == position[i])]
            if kept:
                addresses = [addresses[k] for k in kept]
                values = [values[k] for k in kept]
        if isinstance(c, Arc):
            # Actual decoded start accounts for earlier rounding.
            addresses.extend(d.centers[i] for i in (u, v))
            end, offsets = self.circular_values(c)
            values = [end[i] for i in axes] + [offsets[i] for i in (u, v)]
        if motion.feed_mm_min is not None:
            per_rev = getattr(self, '_feed_rev', None)
            if per_rev and motion.kind in ('rapid', 'shift'):
                raise ValueError('a programmed traverse feed cannot be written in feed per revolution mode')
            addresses.append(d.feed_word)
            values.append(per_rev or motion.feed_mm_min)
        carried = getattr(self, '_pending_compensation', None) or ()
        if carried and (isinstance(c, Arc) or effect not in ('rapid', 'linear')):
            raise ValueError('cutter compensation turns on/off over a straight G0/G1 move')
        self._pending_compensation = None
        self.emit(d.code(effect), *carried, *self.words(addresses, values))

    def tap(self, motion):
        """A tapping pair: the downward motion is the whole cycle; the return
        is part of it (G33.1 returns by itself; G84 needs G80 afterwards)."""
        d = self.machine.dialect
        c = motion.curve
        commands = {x.effect for x in d.commands}
        if getattr(self, '_feed_rev', None) or getattr(self, '_css', False):
            raise ValueError('tapping is written at a fixed rpm with feeds per minute (G97, G94)')
        direction = getattr(self, '_spindle_direction', None)
        if direction not in ('cw', 'ccw'):
            raise ValueError('tapping needs the running spindle direction (the thread hand) known to the post')
        left = direction == 'ccw'
        cycle = 'tap_cycle_left' if left else 'tap_cycle'
        if c.end[2] > c.start[2]:
            if cycle in commands:
                self.emit(d.code('cycles_off'))
            elif d.parentheses_comments:
                self.comment('G33.1 returns to the start')
            else:
                raise ValueError('tapping return needs a block: declare tap_cycle (G84/G80) or comments')
            return
        rpm = getattr(self, '_rpm', 0)
        if not rpm:
            raise ValueError('tapping needs the spindle running')
        if 'tap_synchronized' not in commands and cycle in commands:
            self.cycle_plane()
        scale = 25.4 if self.machine.output_units == 'inch' else 1
        if 'tap_synchronized' in commands:
            # Pitch per spindle revolution, written exactly enough that the
            # decoded feed (pitch x rpm) matches the programmed feed.
            pitch = motion.feed_mm_min / rpm / scale
            self.emit(
                d.code('tap_synchronized'),
                self.word(d.axes[2], c.end[2]),
                'K' + (f'{pitch:.6f}'.rstrip('0').rstrip('.')),
            )
        elif cycle in commands and d.tap_pitch_word is not None:
            # Lead per spindle revolution, always with a decimal point so no
            # control reinterprets it as implied decimals.
            lead = f'{motion.feed_mm_min / rpm / scale:.6f}'.rstrip('0')
            self.emit(
                d.code(cycle),
                *self.words((d.axes[0], d.axes[1], d.axes[2], 'R'), (c.end[0], c.end[1], c.end[2], c.start[2])),
                d.tap_pitch_word + lead,
            )
        elif cycle in commands:
            self.emit(
                d.code(cycle),
                *self.words(
                    (d.axes[0], d.axes[1], d.axes[2], 'R', d.feed_word),
                    (c.end[0], c.end[1], c.end[2], c.start[2], motion.feed_mm_min),
                ),
            )
        elif left:
            raise ValueError(
                'this machine dialect declares no left-hand tapping (tap_synchronized G33.1, or tap_cycle_left '
                'such as G74): a left-hand tap cannot be written for it'
            )
        else:
            raise ValueError('this machine dialect declares no tapping cycle (tap_synchronized or tap_cycle)')

    def circular_values(self, curve):
        """Return representable endpoint and incremental IJK values in mm.

        Custom circular block layouts can use this with ``words``. Selection
        keeps the configured precision and complete-curve error budget. The
        independent decoder still reads actual emitted words. Overridden numeric
        formatters retain control and remain subject to those same checks; a
        post whose formatter keeps every word's standard value (it only
        appends a decimal point, say) overrides this to return
        ``exact_circular_values(curve)``.
        """
        if (
            getattr(self.number, '__func__', None) is PostProcessor.number
            and getattr(self.word, '__func__', None) is PostProcessor.word
        ):
            return self.exact_circular_values(curve)
        return curve.end, tuple(c - s for c, s in zip(curve.center, self.position_mm))

    def exact_circular_values(self, curve):
        """The endpoint and IJK values the standard formatter can write for
        ``curve`` from the current position with start and end radius
        consistent within the dialect's radius tolerance (exactly, at 0), and
        the written arc within ``min(machine.tolerance_mm, setup_tolerance_mm)``
        of ``curve`` (or ``machine.tolerance_mm`` when ``setup_tolerance_mm``
        is None). Raises ``ValueError`` naming the arc when no such words exist
        at the machine's decimals. Only valid for a formatter that writes these
        values as the standard one does."""
        setup = getattr(self, 'setup_tolerance_mm', None)
        tolerance = self.machine.tolerance_mm if setup is None else min(self.machine.tolerance_mm, setup)
        try:
            end, offsets = native.round_circular_words(
                _json(curve.to_dict()),
                tuple(self.position_mm),
                25.4 if self.machine.output_units == 'inch' else 1,
                self.machine.decimals,
                self.geometry_tolerance_mm,
                tolerance,
                self.machine.dialect.radius_tolerance_mm,
                self.machine.dialect.radius_relative_tolerance,
                self.machine.max_sweep_rad,
                self.machine.dialect.arc_word_mismatch_mm,
            )
        except ValueError as error:
            if setup is not None and setup < self.machine.tolerance_mm:
                raise ValueError(
                    f'{error}. Arc {curve.start} -> {curve.end} cannot be written as G2/G3 within '
                    f"the setup's tolerance_mm ({setup:g} mm) at {self.machine.decimals} decimals "
                    f'({self.machine.output_units}). Use lowering=LoweringOptions(native_arcs=True) '
                    f'to emit checked line segments for only such arcs, '
                    f'Machine(decimals={self.machine.decimals + 1}) if the controller accepts that '
                    f'precision, or a larger setup tolerance_mm.'
                ) from error
            raise ValueError(
                f'{error}. Arc {curve.start} -> {curve.end} cannot be written as G2/G3 at '
                f'{self.machine.decimals} decimals ({self.machine.output_units}). Use '
                f'lowering=LoweringOptions(native_arcs=True) to emit checked line segments for '
                f'only such arcs, or Machine(decimals={self.machine.decimals + 1}) if the controller '
                f'accepts that precision.'
            ) from error
        return tuple(end), tuple(offsets)

    def on_finish(self):
        d = self.machine.dialect
        for effect in ('spindle_off', 'coolant_off', 'length_off', 'end'):
            # Omit a stop only when this post knows the state is already off.
            if effect == 'spindle_off' and getattr(self, '_spindle_on', True) is False:
                continue
            if effect == 'coolant_off' and getattr(self, '_coolant_mode', None) == 'off':
                continue
            self.emit(d.code(effect))


class GCodeDecoder(_TransactionCopy):
    """Actual-output parser, independent of formatter helpers/source geometry.

    The supplied dialect defines semantics. Only attribution (ID/operation/kind)
    is read from context; coordinates/feed/tool/offset/spindle come from NC words.
    Unknown words/modal effects fail instead of becoming unverifiable no-ops.
    """

    version = 'configured_gcode_v2'

    def __init__(self, machine, program):
        self.machine = machine
        self.position = tuple(program.initial_position_mm)
        self.units = None
        self.plane = None
        self.ready = set(machine.dialect.fixed_modes)
        self.active = None
        self.selected = None
        self.length = None
        self.tool_pending = False
        # The program's declared start, and the tool change whose regroup
        # rapid is still to be read (a lathe's preserve_carriage with
        # tool_change_tip_within_mm: see regroup_pending).
        self._start = tuple(program.initial_position_mm)
        self._regroup = None
        self.offset = None
        self.rpm = 0
        self.coolant = 'off'
        self.ended = False
        self.direction = 'cw'
        self.tap_return = None
        self.cycle_active = False
        self.cycle_returned_to_r = False
        # Lathe modes: constant surface speed (m/min, rpm limit), its G50
        # limit, and the feed per revolution in effect.
        self.css = None
        self.css_max = None
        self.feed_rev = None
        # A decoded drilling cycle's moves (end, feed, rapid) and dwell
        # ('dwell', seconds), handed out one per covered source event.
        self.cycle_queue = []
        self.cycle_initial = None
        self.compensation = 'off'
        # The blocks of the last read() held as moving no axis (hold_axes).
        self.held = ()
        self._holding = False
        # Controller compensation by a whole amount: the written moves of
        # the stretch being read (begin_stretch .. end_stretch), the moves
        # read since the beam last fired, and whether the beam must go off
        # before the next move (unwritten compensation: the controller
        # offsets every move it cuts).
        self._stretch = None
        self._since_beam = None
        self._stop_due = False

        # Beam tools: the spindle words fire and stop their beam.
        def shape(t):
            c = t['cutter'] if isinstance(t, dict) else t.cutter
            s = c['shape'] if isinstance(c, dict) else dict(c.shape)
            return s.get('kind')

        self.beams = frozenset((t['id'] if isinstance(t, dict) else t.id) for t in program.tools if shape(t) == 'beam')
        # The beam process the decoded program selected (beam_mark='mode':
        # True marking, False cutting, None before its first selection).
        self.beam_marking = None
        # Probing cycles: the declared stylus ball (or cutter) radii, and
        # the O-word labels already used in this program.
        self.probes = frozenset(
            (t['id'] if isinstance(t, dict) else t.id) for t in program.tools if shape(t) == 'probe'
        )
        self.tool_radii = tuple(_tool_radii(program.tools).items())
        self.probe_labels = frozenset()
        rules = {}
        for c in machine.dialect.commands:
            key = (c.code[0], float(c.code[1:])) if c.code[1:2].isdigit() else c.code
            rules[key] = c.effect
        for i, code in enumerate(machine.dialect.work_offsets):
            rules[(code[0], float(code[1:]))] = ('work_offset', i + 1)
        self.rules = MappingProxyType(rules)
        self._compiled_rules = self.rules
        self._required = _REQUIRED | {c.effect for c in machine.dialect.commands if c.effect in _OPTIONAL_EFFECTS}

    def validate_initialized(self):
        required = self._required
        if not required <= self.ready:
            raise ValueError('incomplete explicit decoder modal initialization: ' + str(sorted(required - self.ready)))

    @property
    def regroup_pending(self):
        """True after a T word that left the new tool's point unknown within
        the machine's ``tool_change_tip_within_mm`` (a lathe whose tool
        change moves no axis, #421), until the regroup block is read: the
        rapid of X and Z to the program's start position. That one rapid may
        move both axes off a straight line (the tool was checked over the
        whole box holding every such path), so a decoder that refuses
        two-axis rapids lets it through to ``GCodeDecoder.read_line``, which
        refuses every other block while this is true."""
        return self._regroup is not None

    def _regroup_problem(self):
        """What a program owes after a T word under
        ``tool_change_tip_within_mm``, for a refusal."""
        d = self.machine.dialect
        within = self.machine.tool_change_tip_within_mm
        return (
            f'after the tool change to {self._regroup.tool!r} its tip is only known to be within radius '
            f'±{within[0]:g} mm, z ±{within[1]:g} mm of where the tool before it stopped (the machine keeps the '
            'carriage and states tool_change_tip_within_mm), so the next block must be the rapid of both axes to '
            f'the start position, radius {self._start[0]:g}, z {self._start[2]:g} mm '
            f'({d.code("rapid")} {d.axes[0]}.. {d.axes[2]}..), and nothing else; '
        )

    def _read_regroup(self, effects, values):
        """The block after a T word under ``tool_change_tip_within_mm``: the
        regroup rapid, and nothing else. Only then is the position known."""
        d = self.machine.dialect
        x, z = d.axes[0], d.axes[2]
        if effects != ['rapid'] or set(values) != {x, z}:
            raise ValueError(
                self._regroup_problem() + 'this block is not that rapid. Post the program again; do not edit '
                'the blocks of a tool change'
            )
        self.validate_initialized()
        target = (values[x] * self.units * (0.5 if d.x_diameter else 1), self._start[1], values[z] * self.units)
        if any(abs(a - b) > self.machine.tolerance_mm for a, b in zip(target, self._start)):
            raise ValueError(
                self._regroup_problem() + f'this rapid goes to radius {target[0]:g}, z {target[2]:g} mm instead. '
                'Post the program again; do not edit the blocks of a tool change'
            )
        change = self._regroup
        self.position = target
        self._regroup = None
        self.tool_pending = False
        return [replace(change, position_after_mm=target)]

    def beam_on_at_rest(self):
        """Whether the fired beam is on while the machine stands still, as
        the blocks read so far leave the controller: asked at every dwell
        read with the beam fired, and a dwell with the beam off is refused
        (the pierce it stands for would not happen). A beam fired with M3
        stays on; one fired with M4 (beam_effect 'spindle_ccw': GRBL dynamic
        laser power) is off at rest. A decoder for a controller with more
        states than that answers from the blocks it has read."""
        return self.machine.dialect.beam_effect != 'spindle_ccw'

    def hold_axes(self):
        """Call from ``read_line`` while reading a block that sets an offset
        or a mode and moves no axis, whose axis words are parameters of that
        setting (``G52 X0 Y0 Z0``): cite the controller's manual where it is
        called. The machine check then leaves the axes the block names where
        they were, and the post keeps them placed; any other block that names
        an axis commands it. ``held`` gives, after ``read``, one flag per
        block (empty when none was held)."""
        self._holding = True

    def unwritten_compensation(self):
        """(side, amount_mm) when this machine's controller applies a whole
        compensation amount from its own setup with no word in the program
        (a premise its owner declares), else None. It then offsets every
        move cut between the beam firing and going off: the first is the
        entry move, the last the cancel move."""
        return None

    def begin_stretch(self):
        """The blocks read until ``end_stretch`` are one compensated
        stretch: the controller offsets the written moves by a whole amount
        (G41/G42 with ``compensation_amount_word``, or the machine's
        ``unwritten_compensation``), joining each with the next, so a move
        is known only once the move after it is read. Its moves read back as
        placeholders (``StretchMove``) until then."""
        if self._stretch is not None:
            raise ValueError('a compensated stretch starts inside another one')
        self._stretch = dict(state='before', side=None, amount=None, moves=[])

    def end_stretch(self):
        """The tool-center moves of the stretch just read, in order: the
        written moves offset by the controller (``replay_compensation``)."""
        stretch, self._stretch = self._stretch, None
        if stretch is None or stretch['state'] != 'done':
            raise ValueError('a compensated stretch must end with compensation off and its cancel move')
        moves = stretch['moves']
        path = self.replay_compensation(stretch['side'], stretch['amount'], [m.curve for m in moves])
        if len(path) != len(moves):
            raise ValueError('the replayed compensation has another number of moves than was written')
        if self.unwritten_compensation() is not None:
            self._stop_due = True
        return [replace(m, curve=c) for m, c in zip(moves, path)]

    def replay_compensation(self, side, amount_mm, curves):
        """Where the controller runs the tool for the written ``curves`` (the
        entry move, the compensated moves, the cancel move) compensated by
        ``amount_mm`` to ``side``: each offset, joined with the next at their
        intersection (camlib.controller_offset; subclass for a controller
        that differs)."""
        out = json.loads(
            native.replay_controller_offset(
                _json([c.to_dict() for c in curves]), side, amount_mm, self.machine.tolerance_mm
            )
        )
        # Where the model does not decide the controller's path (rounded
        # words a hair off tangent): added to each move's checked deviation.
        self.compensation_residual_mm = out['residual_mm']
        return [_curve(c) for c in out['path']]

    def _in_stretch(self, result, lines, context):
        """Placeholders for the moves of a compensated stretch; the
        unwritten compensation changes where the controller makes them."""
        stretch = self._stretch
        unwritten = self.unwritten_compensation()
        if stretch is not None and unwritten is not None and not lines and context is None:
            # An event that wrote nothing: where this controller turns its
            # own compensation on (right after the beam fires) or off (for
            # the last move before it goes off).
            side, amount = unwritten
            if stretch['state'] == 'before':
                if not self.rpm or self._since_beam != 0:
                    raise ValueError(
                        'this controller offsets every move it cuts by its own kerf: its compensation starts '
                        'with the first move after the torch fires'
                    )
                result = [CutterCompensation(side, 'xy', amount)]
                self.compensation = side
            elif stretch['state'] == 'on':
                result = [CutterCompensation('off', 'xy')]
                self.compensation = 'off'
        out = []
        for e in result:
            if isinstance(e, (Beam, BeamStart, BeamMark)):
                if e.power_percent:
                    self._since_beam = 0
                else:
                    self._since_beam = None
                    self._stop_due = False
            if isinstance(e, CutterCompensation) and (e.amount_mm is not None or (stretch and e.side == 'off')):
                if stretch is None:
                    raise ValueError(
                        "controller compensation by a whole amount is read only as one stretch (the controller "
                        'joins each move with the next)'
                    )
                if e.side != 'off' and stretch['state'] == 'before':
                    stretch.update(state='on', side=e.side, amount=e.amount_mm)
                elif e.side == 'off' and stretch['state'] == 'on':
                    stretch['state'] = 'off'
                else:
                    raise ValueError('controller compensation must turn on, then off, once in its stretch')
            if isinstance(e, Motion):
                if self._stop_due:
                    raise ValueError(
                        'this controller offsets every move it cuts by its own kerf: the torch must go off '
                        'after the cancel move'
                    )
                if self._since_beam is not None:
                    self._since_beam += 1
                if stretch is not None:
                    if stretch['state'] not in ('on', 'off'):
                        raise ValueError('a move in a compensated stretch outside its compensation')
                    stretch['moves'].append(e)
                    if stretch['state'] == 'off':
                        stretch['state'] = 'done'
                    e = StretchMove(len(stretch['moves']) - 1)
                elif unwritten is not None and self.rpm and e.kind != 'rapid':
                    raise ValueError(
                        'this controller offsets every move it cuts by its own kerf (unwritten compensation): '
                        'only planned compensated loops can be cut on it, not crop, skeleton, chain or '
                        'micro-joint moves'
                    )
            out.append(e)
        return out

    def read(self, lines, context=None):
        return self._in_stretch(self._read(lines, context), lines, context)

    def _read(self, lines, context=None):
        self.held = ()
        if context is not None and 'probe' in context:
            if self.cycle_queue or self.cycle_active or self.tap_return is not None:
                raise ValueError('a probing cycle cannot start inside another cycle')
            return self._probe_block(lines, context['probe'])
        if not lines and self.cycle_queue:
            return [self._cycle_effect(context)]
        if self.cycle_queue:
            raise ValueError('canned cycle moves still pending')
        result = []
        pending = self.tap_return
        held = []
        for line in lines:
            self._holding = False
            result.extend(self.read_line(line, context))
            held.append(self._holding)
        self._holding = False
        if self._regroup is not None:
            # The tool change's blocks end without its regroup rapid.
            raise ValueError(
                self._regroup_problem() + 'the tool change was written without it. The post must write it right '
                'after the T word (GCodePost.on_tool_change does)'
            )
        if any(held):
            self.held = tuple(held)
        if pending is not None:
            # The block after a tapping cycle is its return: G33.1 returns by
            # itself; a G84 cycle returns to R and must then be cancelled (G80).
            if context is None or context.get('kind') != 'tap' or result or self.cycle_active:
                raise ValueError('a tapping cycle must be followed by its return (and G80 for a canned cycle)')
            start, bottom, feed = pending
            result.append(
                Motion(context['id'], context['operation'], self.active.tool, Line(bottom, start), feed, 'tap')
            )
            self.position = start
            self.tap_return = None
        return result

    def read_line(self, line, context=None):
        if self.ended:
            raise ValueError('NC after program end')
        if len(line) > 1024 or _INVALID_BLOCK.search(line):
            raise ValueError('invalid NC physical block')
        body = line.split(';', 1)[0].strip().upper()
        d = self.machine.dialect
        if '(' in body or ')' in body:
            if not d.parentheses_comments:
                raise ValueError('parentheses are not comments in this dialect')
            body = re.sub(r'\([^()]*\)', ' ', body)
            if '(' in body or ')' in body:
                raise ValueError('nested/unclosed NC comment')
        if not body.strip():
            return []
        if body.strip() in self.rules and isinstance(self.rules[body.strip()], str):
            effects = [self.rules[body.strip()]]
            values = {}
        else:
            effects = []
            values = {}
            tokens = _WORD.findall(body)
            if _WORD.sub('', body).strip():
                raise ValueError('unsupported NC syntax')
            for word, number in tokens:
                value = float(number)
                if not math.isfinite(value) or abs(value) > 1e9:
                    raise ValueError('invalid NC value')
                if word in 'GM' or (word, value) in self.rules:
                    try:
                        effects.append(self.rules[(word, value)])
                    except KeyError:
                        raise ValueError(f'undeclared controller command {word}{number}') from None
                elif word == 'N':
                    if value < 0 or value != int(value):
                        raise ValueError('invalid line number')
                else:
                    if word in values:
                        raise ValueError('duplicate NC word')
                    values[word] = value
        if self._regroup is not None:
            return self._read_regroup(effects, values)
        if self.tap_return is not None and (len(effects) != 1 or effects[0] != 'cycles_off'):
            raise ValueError('a tapping cycle must be followed by its return (and G80 for a canned cycle)')
        if len(effects) == 1 and effects[0] in ('rapid', 'linear', 'arc_cw', 'arc_ccw'):
            if self.cycle_active:
                raise ValueError('canned cycle still active: cancel it (G80) before other motion')
            motion = self._motion(effects[0], values, context)
            return [] if motion is None else [motion]
        radius = {'radius_left', 'radius_right', 'radius_off'}
        if (
            d.compensation_with_move
            and len(effects) == 2
            and effects[0] in ('rapid', 'linear')
            and effects[1] in radius
        ):
            # Start-up/cancel in the move block: the change, then the move.
            if self.cycle_active:
                raise ValueError('canned cycle still active: cancel it (G80) before other motion')
            change = self._compensation(effects[1], values)
            motion = self._motion(
                effects[0],
                {k: v for k, v in values.items() if k != d.compensation_word or effects[1] == 'radius_off'},
                context,
            )
            if motion is None or motion.curve.start == motion.curve.end:
                raise ValueError('cutter compensation needs a move in its block')
            return [*change, motion]
        if (
            len(effects) == 1
            and (effects[0] in ('tap_cycle', 'tap_cycle_left') or effects[0] in _DRILL_CYCLES.values())
            and 'xy' in self.machine.planes
            and self.plane != 'xy'
        ):
            # Canned cycles drill along Z only in G17 (#183); G33.1 always taps along Z.
            raise ValueError('canned cycles drill along Z only in G17: select G17 before the cycle')
        if len(effects) == 1 and effects[0] in ('tap_synchronized', 'tap_cycle', 'tap_cycle_left'):
            return [self._tap(effects[0], values, context)]
        if len(effects) == 1 and effects[0] == 'thread_synchronized':
            return [self._thread(values, context)]
        if len(effects) == 1 and effects[0] in _DRILL_CYCLES.values():
            return self._drill_cycle(effects[0], values, context)
        if self.cycle_active and effects not in (['cycles_off'], ['cycle_return_initial'], ['cycle_return_r']):
            raise ValueError('canned cycle still active: cancel it (G80) first')
        if 'css_on' in effects:
            return self._surface_speed(effects, values)
        if effects == ['css_limit']:
            s = values.get(d.speed_word)
            if set(values) != {d.speed_word} or not 0 < s <= self.machine.max_spindle_rpm:
                raise ValueError('the CSS limit block sets S (rpm) alone, within the machine maximum')
            self.css_max = s
            return []
        if effects == ['feed_per_rev']:
            f = values.get(d.feed_word)
            if set(values) != {d.feed_word} or not f > 0:
                raise ValueError('feed per revolution needs its F word alone')
            self.feed_rev = f * self.units
            return [FeedPerRev(self.feed_rev)]
        groups = [_GROUPS.get(e, e) if isinstance(e, str) else 'work' for e in effects]
        if len(groups) != len(set(groups)):
            raise ValueError('conflicting modal commands in one block')
        # Restrict semantic event order deliberately: independent state setters may
        # share a block; tool/spindle/coolant/motion/end transitions remain separate.
        state_only = _STATE_ONLY
        transitions = [e for e in effects if not isinstance(e, str) or e not in state_only]
        if len(transitions) > 1 or transitions and len(effects) > 1:
            raise ValueError('separate controller state transitions into individual blocks')
        output = []
        used = set()
        for effect in effects:
            if effect in ('units_mm', 'units_inch'):
                self.units = 1 if effect == 'units_mm' else 25.4
                self.ready.add('units')
            elif effect in ('plane_xy', 'plane_xz', 'plane_yz'):
                self.plane = effect[6:]
                if self.machine.planes and self.plane not in self.machine.planes:
                    raise ValueError('plane not supported by machine definition')
                self.ready.add('plane')
            elif effect == 'length_off':
                self.length = None
                self.ready.add('length')
            elif effect == 'cycles_off':
                self.cycle_active = False
                self.ready.add(effect)
            elif effect in ('radius_left', 'radius_right') or effect == 'radius_off' and self.compensation != 'off':
                if d.compensation_with_move:
                    raise ValueError('this controller turns cutter compensation on/off in the block of an XY move')
                used.add(d.compensation_word)
                if d.compensation_amount_word is not None:
                    used.add(d.compensation_amount_word)
                output.extend(self._compensation(effect, values))
            elif effect == 'rpm_mode':
                self.css = None
                self.ready.add(effect)
            elif effect == 'feed_per_minute':
                self.ready.add(effect)
                if self.feed_rev is not None:
                    self.feed_rev = None
                    output.append(FeedPerRev(0))
            elif effect in ('cycle_return_initial', 'cycle_return_r'):
                self.ready.difference_update(('cycle_return_initial', 'cycle_return_r'))
                self.ready.add(effect)
            elif effect in state_only:
                self.ready.add(effect)
            elif isinstance(effect, tuple):
                number = effect[1]
                if number != self.machine.work_offset:
                    raise ValueError('NC work offset differs from machine setup')
                self.offset = number
                output.append(WorkOffset(number))
            elif effect == 'tool_change':
                if d.tool_change != 'm6' or self.selected is None:
                    raise ValueError('unexpected M6/tool selection')
                self._activate(self.selected)
            elif effect == 'length_on':
                if d.length_activation != 'explicit':
                    raise ValueError('unexpected global length command')
                used.add(d.length_word)
                output.append(self._length(values.get(d.length_word)))
            elif effect == 'spindle_orient':
                if self.active is None or self.tool_pending or d.oriented_edge_deg is None:
                    raise ValueError('NC oriented spindle stop without tool or declared orientation')
                self.rpm = 0
                output.append(SpindleOrient(d.oriented_edge_deg))
            elif (
                effect in ('spindle_off', 'spindle_cw', 'spindle_ccw')
                and self.active is not None
                and self.active.tool in self.beams
            ):
                if d.beam_s_max is None:
                    raise ValueError('NC beam without a declared beam_s_max')
                if effect == 'spindle_off':
                    self.rpm = 0
                    output.append(Beam(0))
                else:
                    if effect != d.beam_effect or self.tool_pending:
                        raise ValueError('NC beam word differs from the declared beam_effect')
                    used.add(d.speed_word)
                    s = values.get(d.speed_word)
                    if s is None or not 0 < s <= d.beam_s_max:
                        raise ValueError('NC beam power S outside 0..beam_s_max')
                    self.rpm = s
                    if d.beam_mark == 'mode':
                        if self.beam_marking is None:
                            raise ValueError('NC beam on before its process (mark_mode or cut_mode) is selected')
                        marking = self.beam_marking
                    else:
                        # 'power': no word tells a marking beam from a cutting
                        # one; the role is the source event's, the power the
                        # word's.
                        marking = d.beam_mark == 'power' and context is not None and context.get('beam_mark') is True
                    output.append((BeamMark if marking else Beam)(s / d.beam_s_max * 100))
            elif effect in ('mark_mode', 'cut_mode'):
                if (
                    d.beam_mark != 'mode'
                    or self.active is None
                    or self.tool_pending
                    or self.active.tool not in self.beams
                    or self.rpm != 0
                ):
                    raise ValueError("NC beam process selection needs beam_mark='mode', the beam tool and the beam off")
                self.beam_marking = effect == 'mark_mode'
            elif effect in ('height_control_on', 'height_control_off'):
                if d.height_control_word is not None:
                    word = d.height_control_word[0]
                    used.add(word)
                    if values.get(word) != float(d.height_control_word[1:]):
                        raise ValueError('NC height control word differs')
                output.append(HeightControl(effect == 'height_control_on'))
            elif effect in ('spindle_off', 'spindle_cw', 'spindle_ccw'):
                if effect == 'spindle_off':
                    self.rpm = 0
                    self.ready.add('spindle_off')
                else:
                    if self.active is None or self.tool_pending:
                        raise ValueError('NC spindle without assigned tool/length')
                    if self.css is not None:
                        raise ValueError('S is a surface speed in G96 mode: G97 before an rpm')
                    used.add(d.speed_word)
                    self.rpm = values.get(d.speed_word)
                    if self.rpm is None or not 0 < self.rpm <= self.machine.max_spindle_rpm:
                        raise ValueError('invalid NC spindle')
                    self.direction = 'ccw' if effect == 'spindle_ccw' else 'cw'
                output.append(Spindle(self.rpm, 'ccw' if effect == 'spindle_ccw' else 'cw'))
            elif effect in ('coolant_off', 'flood', 'mist'):
                if effect == 'coolant_off':
                    self.coolant = 'off'
                    self.ready.add('coolant_off')
                else:
                    if self.coolant != 'off':
                        raise ValueError('exclusive coolant change requires off first')
                    self.coolant = effect
                output.append(Coolant(self.coolant))
            elif effect in ('stop', 'optional_stop'):
                output.append(Stop(effect == 'optional_stop'))
            elif effect == 'dwell':
                seconds = values.get(d.dwell_word)
                used.add(d.dwell_word)
                if seconds is None or not (math.isfinite(seconds) and seconds > 0):
                    raise ValueError('NC dwell needs a positive time')
                if d.dwell_max_s is None:
                    raise ValueError(
                        f'dwell {seconds} s cannot be decoded: '
                        'the dialect declares no dwell range (GCodeDialect.dwell_max_s)'
                    )
                if seconds > d.dwell_max_s:
                    raise ValueError(
                        f'NC dwell {seconds} s exceeds the controller range {d.dwell_max_s} s '
                        '(GCodeDialect.dwell_max_s)'
                    )
                if (
                    self.active is not None
                    and self.active.tool in self.beams
                    and self.rpm
                    and not self.beam_on_at_rest()
                ):
                    raise ValueError('NC ' + _dark_dwell(d, seconds))
                output.append(Dwell(seconds))
            elif effect == 'end':
                if (
                    self.rpm != 0
                    or self.coolant != 'off'
                    or self.length is not None
                    or self.tool_pending
                    or self.compensation != 'off'
                ):
                    raise ValueError('program end requires stopped spindle/coolant and cancelled length')
                self.ended = True
            else:
                raise ValueError('unsupported declared effect')
        if d.tool_word in values:
            if effects:
                raise ValueError('select tool in its own block')
            used.add(d.tool_word)
            number = values[d.tool_word]
            if number != int(number):
                raise ValueError('tool must be integer')
            self.selected = int(number)
            if d.tool_change == 'lathe_t':
                # T<nn><oo>: tool nn with its offset oo, in one word.
                self.selected = int(number) // 100
                regroup = self._activate(self.selected)
                change = self._length(int(number) % 100)
                if regroup:
                    # The tool's point is not known until its regroup rapid
                    # is read: the change is reported with that block, and
                    # until then the tool transition is not complete.
                    self._regroup = change
                    self.tool_pending = True
                else:
                    output.append(change)
            elif d.tool_change == 'direct_t':
                self._activate(self.selected)
        if d.length_word in values and d.length_word not in used:
            if d.length_activation != 'tool_edge' or effects and effects != ['tool_change']:
                raise ValueError('unexpected length word')
            used.add(d.length_word)
            number = values[d.length_word]
            if number == 0:
                self.length = None
                self.ready.add('length')
            else:
                output.append(self._length(number))
        if set(values) - used:
            raise ValueError('unused/unsupported NC words: ' + str(sorted(set(values) - used)))
        return output

    def _motion(self, effect, values, context):
        d = self.machine.dialect
        used = set()
        self.validate_initialized()
        if context is None or self.active is None or self.length is None or self.offset is None or self.tool_pending:
            raise ValueError('NC motion with unknown attribution/tool/length/offset')
        start = self.position
        end = list(start)
        for i, axis in enumerate(d.axes):
            if axis in values:
                end[i] = values[axis] * self.units * (0.5 if i == 0 and d.x_diameter else 1)
                used.add(axis)
        end = tuple(end)
        feed = None
        if effect != 'rapid':
            feed = values.get(d.feed_word)
            used.add(d.feed_word)
            if feed is None or feed <= 0:
                raise ValueError('NC motion needs positive explicit feed')
            feed *= self.units
        if feed is not None and self.feed_rev is not None:
            if abs(feed - self.feed_rev) > 1e-12 * max(1, feed):
                raise ValueError('NC feed differs from the feed per revolution in effect (G95 F)')
        curve = Line(start, end)
        if effect in ('arc_cw', 'arc_ccw'):
            u, v, a = {'xy': (0, 1, 2), 'xz': (2, 0, 1), 'yz': (1, 2, 0)}[self.plane]
            center = list(start)
            offset = [0.0, 0.0, 0.0]
            for i in (u, v):
                word = d.centers[i]
                if word not in values:
                    raise ValueError('NC arc needs both center offsets')
                offset[i] = values[word] * self.units
                center[i] += offset[i]
                used.add(word)
            x, y = start[u] - center[u], start[v] - center[v]
            ex, ey = end[u] - center[u], end[v] - center[v]
            r1, r2, error = arc_radii((start[u], start[v]), (end[u], end[v]), (offset[u], offset[v]), self.units)
            if r1 < 1e-6 or not d.radius_accepts(r1, r2, error):
                raise ValueError('NC arc radius mismatch/collapse exceeds declared decoder model')
            angle = math.atan2(x * ey - y * ex, x * ex + y * ey)
            sweep = angle % math.tau if effect == 'arc_ccw' else -((-angle) % math.tau)
            if sweep == 0:
                sweep = math.tau if effect == 'arc_ccw' else -math.tau
            curve = (Arc if end[a] == start[a] else Helix)(start, end, tuple(center), sweep, self.plane)
        if feed is not None and self.feed_rev is not None:
            # Per minute: at the highest spindle speed along the move.
            top = native.css_rpm_bound(_json(curve.to_dict()), *self.css) if self.css else self.rpm
            if not top > 0:
                raise ValueError('feed per revolution with the spindle stopped')
            feed = self.feed_rev * top
        motion = Motion(
            context['id'],
            context['operation'],
            self.active.tool,
            curve,
            feed,
            _kind(effect == 'rapid', context['kind']),
        )
        if set(values) - used:
            raise ValueError('unused/unsupported NC words: ' + str(sorted(set(values) - used)))
        self.position = end
        # A coordinate block can legitimately round to the current position.
        # Native intent checking must prove that its whole source line fits the
        # output tolerance; it never becomes a fake zero-length stock sweep.
        return None if effect in ('rapid', 'linear') and end == start else motion

    def _compensation(self, effect, values):
        """G41/G42 with the active tool's D register, or G40 while active."""
        d = self.machine.dialect
        if effect == 'radius_off':
            if self.compensation == 'off':
                self.ready.add(effect)
                return []
            self.compensation = 'off'
            self.ready.add(effect)
            return [CutterCompensation('off', self._compensation_plane())]
        if self.active is None or self.tool_pending or self.compensation != 'off':
            raise ValueError('cutter compensation needs an active tool and must be off before it is turned on')
        amount_word = d.compensation_amount_word
        if amount_word is not None and amount_word in values:
            amount = values[amount_word] * self.units if self.units else None
            if amount is None or not 0 < amount <= 1e3:
                raise ValueError('a compensation amount must be positive, in declared units')
            self.compensation = 'left' if effect == 'radius_left' else 'right'
            return [CutterCompensation(self.compensation, self._compensation_plane(), amount)]
        if d.compensation_register:
            if not d.compensation_word_free():
                raise ValueError('compensation word is not free in this dialect')
            if (
                values.get(d.compensation_word) != self.active.diameter_register
                or self.active.diameter_register is None
            ):
                raise ValueError('cutter compensation D register differs from the active tool\'s declared register')
        self.compensation = 'left' if effect == 'radius_left' else 'right'
        return [CutterCompensation(self.compensation, self._compensation_plane())]

    def _compensation_plane(self):
        # G18 on a lathe: XZ; otherwise the mill's XY.
        return 'xz' if self.plane == 'xz' else 'xy'

    def _surface_speed(self, effects, values):
        """G96 S<speed> M3/M4 with its rpm limit (G50 before, or a word here)."""
        d = self.machine.dialect
        commands = {c.effect for c in d.commands}
        rest = [e for e in effects if e != 'css_on']
        if len(rest) != 1 or rest[0] not in ('spindle_cw', 'spindle_ccw'):
            raise ValueError('constant surface speed is written with its spindle direction in one block')
        if self.active is None or self.tool_pending or self.active.tool in self.beams:
            raise ValueError('NC constant surface speed without an assigned (non-beam) tool')
        words = {d.speed_word}
        if 'css_limit' in commands:
            limit = self.css_max
        else:
            words.add(d.css_limit_word)
            limit = values.get(d.css_limit_word)
        s = values.get(d.speed_word)
        if (
            set(values) != words
            or s is None
            or s <= 0
            or limit is None
            or not 0 < limit <= self.machine.max_spindle_rpm
        ):
            raise ValueError('constant surface speed needs S and its rpm limit within the machine maximum')
        m_min = s * (0.3048 if self.units == 25.4 else 1)
        self.css = (m_min, limit)
        self.rpm = limit
        self.direction = 'ccw' if rest[0] == 'spindle_ccw' else 'cw'
        return [SurfaceSpeed(m_min, limit, self.direction)]

    def _drill_cycle(self, effect, values, context):
        """Expand a drilling/boring cycle block (G98/G99 return) into the moves
        and spindle/dwell effects the controller makes, from its actual words
        (LinuxCNC interp_cycles.cc; FANUC 0i-MB 13.1; Centroid 12.28)."""
        d = self.machine.dialect
        used = {*d.axes, 'R', d.feed_word}
        self.validate_initialized()
        if (
            context is not None
            or self.active is None
            or self.length is None
            or self.offset is None
            or self.tool_pending
        ):
            raise ValueError('NC drilling cycle with unknown tool/length/offset')
        if self.feed_rev is not None:
            raise ValueError('drilling cycle in feed per revolution mode')
        if not {'cycle_return_initial', 'cycle_return_r'} & self.ready:
            raise ValueError('drilling cycle without G98/G99 return mode')
        return_to_r = 'cycle_return_r' in self.ready
        if any(w not in values for w in used):
            raise ValueError('drilling cycle needs X Y Z R F')
        x, y, z = (values[a] * self.units for a in d.axes)
        r = values['R'] * self.units
        feed = values[d.feed_word] * self.units
        start = self.position
        z0 = start[2]
        if not (z < r <= z0) or feed <= 0:
            raise ValueError('drilling cycle needs Z < R <= the initial level and a positive feed')
        if not return_to_r and self.cycle_active and z0 != self.cycle_initial and not self.cycle_returned_to_r:
            # FANUC keeps the initial level from where the cycle mode began.
            raise ValueError('a chained canned cycle must start at the same initial level (cancel with G80 first)')
        boring = effect in _BORE_CYCLES
        if boring and (z0 != r or return_to_r or self.cycle_active and z0 != self.cycle_initial):
            raise ValueError('boring cycles are written from the R plane (initial level = R)')
        dwell = None
        if effect in _DWELL_CYCLES:
            if 'P' not in values:
                raise ValueError('dwell cycle needs its dwell P')
            used.add('P')
            dwell = values['P']
            if d.cycle_dwell_unit == 'ms':
                if dwell != int(dwell):
                    raise ValueError('dwell P is whole milliseconds')
                dwell /= 1000
            if not (math.isfinite(dwell) and dwell > 0):
                raise ValueError('invalid drilling cycle dwell')
            if d.dwell_max_s is None:
                raise ValueError(
                    f'dwell {dwell} s cannot be decoded: the dialect declares no dwell range (GCodeDialect.dwell_max_s)'
                )
            if dwell > d.dwell_max_s:
                raise ValueError(
                    f'drilling cycle dwell {dwell} s exceeds the controller range {d.dwell_max_s} s '
                    '(GCodeDialect.dwell_max_s)'
                )
        q = None
        if effect in ('peck_cycle', 'chip_break_cycle', 'fine_bore_cycle'):
            if 'Q' not in values or values['Q'] <= 0:
                raise ValueError('pecking/fine boring cycle needs a positive Q')
            used.add('Q')
            q = values['Q'] * self.units
        if effect == 'fine_bore_cycle' and 'P' in values:
            # G76 takes an optional dwell at the bottom.
            used.add('P')
            dwell = values['P']
            if d.cycle_dwell_unit == 'ms':
                if dwell != int(dwell):
                    raise ValueError('dwell P is whole milliseconds')
                dwell /= 1000
            if not (math.isfinite(dwell) and dwell > 0):
                raise ValueError('invalid drilling cycle dwell')
            if d.dwell_max_s is None:
                raise ValueError(
                    f'dwell {dwell} s cannot be decoded: the dialect declares no dwell range (GCodeDialect.dwell_max_s)'
                )
            if dwell > d.dwell_max_s:
                raise ValueError(
                    f'drilling cycle dwell {dwell} s exceeds the controller range {d.dwell_max_s} s '
                    '(GCodeDialect.dwell_max_s)'
                )
        if set(values) - used:
            raise ValueError('unused/unsupported NC words: ' + str(sorted(set(values) - used)))
        if effect == 'bore_stop_cycle' and (self.rpm <= 0 or self.direction not in ('cw', 'ccw')):
            raise ValueError('G86 needs the spindle running')
        if effect == 'fine_bore_cycle' and (self.rpm <= 0 or self.direction != 'cw' or d.oriented_edge_deg is None):
            raise ValueError('G76 needs the spindle running clockwise and a declared oriented_edge_deg')
        # Items: (end, feed or None, rapid), ('dwell', s), ('spindle', rpm, direction).
        items = [((x, y, z0), None, True), ((x, y, r), None, True)]
        if q is not None and effect != 'fine_bore_cycle':
            current = r - q
            while current > z:
                items.append(((x, y, current), feed, False))
                if effect == 'peck_cycle':
                    items.append(((x, y, r), None, True))
                    items.append(((x, y, current + d.peck_reentry_mm), None, True))
                else:
                    items.append(((x, y, current + d.chip_break_lift_mm), None, True))
                current -= q
        items.append(((x, y, z), feed, False))
        if dwell is not None:
            items.append(('dwell', dwell))
        if effect == 'bore_stop_cycle':
            items += [('spindle', 0, self.direction), ((x, y, z0), None, True), ('spindle', self.rpm, self.direction)]
        elif effect == 'fine_bore_cycle':
            # FANUC 0i-MB 13.1.3: oriented stop, shift away from the edge,
            # rapid out, shift back, spindle clockwise.
            a = math.radians(d.oriented_edge_deg)
            s = (x - q * math.cos(a), y - q * math.sin(a))
            items += [
                ('orient',),
                ((*s, z), None, True),
                ((*s, z0), None, True),
                ((x, y, z0), None, True),
                ('spindle', self.rpm, 'cw'),
            ]
        elif boring:
            items.append(((x, y, r), feed, False))
        return_z = r if return_to_r else self.cycle_initial if self.cycle_active else z0
        items.append(((x, y, return_z), None, True))
        queue = []
        position = start
        for item in items:
            if isinstance(item[0], str):
                queue.append(item)
            elif item[0] != position:
                queue.append(item)
                position = item[0]
        self.cycle_queue = queue
        if not self.cycle_active:
            self.cycle_initial = z0
        self.cycle_active = True
        self.cycle_returned_to_r = return_to_r
        return []

    def _cycle_effect(self, context):
        item = self.cycle_queue.pop(0)
        if item[0] == 'probe':
            if context is None or 'probe' in context:
                raise ValueError('probing cycle move expected')
            _, kind, end, feed = item
            motion = Motion(context['id'], context['operation'], self.active.tool, Line(self.position, end), feed, kind)
            self.position = end
            return motion
        if item[0] in ('dwell', 'spindle', 'orient'):
            if context is not None:
                raise ValueError('canned cycle control effect expected, not a move')
            if item[0] == 'dwell':
                return Dwell(item[1])
            if item[0] == 'orient':
                self.rpm = 0
                return SpindleOrient(self.machine.dialect.oriented_edge_deg)
            self.rpm = item[1]
            return Spindle(item[1], item[2])
        if context is None:
            raise ValueError('canned cycle move expected, not a control event')
        end, feed, rapid = item
        motion = Motion(
            context['id'],
            context['operation'],
            self.active.tool,
            Line(self.position, end),
            feed,
            _kind(rapid, context['kind']),
        )
        self.position = end
        return motion

    def _tap(self, effect, values, context):
        """Decode a tapping cycle at the current XY from its actual words."""
        d = self.machine.dialect
        used = set()
        self.validate_initialized()
        if (
            context is None
            or context.get('kind') != 'tap'
            or self.active is None
            or self.length is None
            or self.offset is None
            or self.tool_pending
        ):
            raise ValueError('NC tapping cycle with unknown attribution/tool/length/offset')
        if self.cycle_active:
            raise ValueError('canned cycle already active')
        if self.css is not None or self.feed_rev is not None:
            raise ValueError('tapping needs G97 and G94')
        # G84 taps right-hand (clockwise in), G74 left-hand (counterclockwise
        # in); G33.1 follows the running direction.
        need = {'tap_cycle': ('cw',), 'tap_cycle_left': ('ccw',)}.get(effect, ('cw', 'ccw'))
        if self.rpm <= 0 or self.direction not in need:
            raise ValueError(
                'tapping needs the spindle running '
                + {'tap_cycle': 'clockwise (M3) for G84', 'tap_cycle_left': 'counterclockwise (M4) for G74'}.get(
                    effect, ''
                )
            )
        start = self.position
        for i in (0, 1):
            if d.axes[i] in values:
                used.add(d.axes[i])
                if values[d.axes[i]] * self.units != start[i]:
                    raise ValueError('tapping cycle must start at its hole position')
        z = values.get(d.axes[2])
        used.add(d.axes[2])
        if z is None:
            raise ValueError('tapping cycle needs Z')
        bottom = (start[0], start[1], z * self.units)
        if effect == 'tap_synchronized':
            pitch = values.get('K')
            used.add('K')
            if pitch is None or pitch <= 0:
                raise ValueError('G33.1 needs a positive K pitch')
            feed = pitch * self.units * self.rpm
        else:
            r = values.get('R')
            used.add('R')
            if r is None or r * self.units != start[2]:
                raise ValueError('tapping cycle R plane must be the current Z')
            if d.tap_pitch_word is not None:
                lead = values.get(d.tap_pitch_word)
                used.add(d.tap_pitch_word)
                if lead is None or lead <= 0:
                    raise ValueError('rigid tapping cycle needs a positive lead')
                feed = lead * self.units * self.rpm
            else:
                feed = values.get(d.feed_word)
                used.add(d.feed_word)
                if feed is None or feed <= 0:
                    raise ValueError('tapping cycle needs a positive feed')
                feed *= self.units
            self.cycle_active = True
        if not bottom[2] < start[2]:
            raise ValueError('tapping cycle must go down')
        if set(values) - used:
            raise ValueError('unused/unsupported NC words: ' + str(sorted(set(values) - used)))
        self.position = bottom
        self.tap_return = (start, bottom, feed)
        return Motion(context['id'], context['operation'], self.active.tool, Line(start, bottom), feed, 'tap')

    def _thread(self, values, context):
        """A spindle-synchronized line: feed = lead x rpm."""
        d = self.machine.dialect
        word = d.thread_lead_word
        self.validate_initialized()
        if context is None or self.active is None or self.length is None or self.offset is None or self.tool_pending:
            raise ValueError('NC threading move with unknown attribution/tool/length/offset')
        if self.cycle_active or self.rpm <= 0 or self.css is not None:
            raise ValueError('threading needs the spindle running at a fixed rpm (G97) and no active cycle')
        lead = values.get(word)
        if lead is None or lead <= 0:
            raise ValueError('threading move needs a positive lead')
        start = self.position
        end = list(start)
        for i, axis in enumerate(d.axes):
            if axis in values:
                end[i] = values[axis] * self.units * (0.5 if i == 0 and d.x_diameter else 1)
        if set(values) - {*d.axes, word}:
            raise ValueError('unused/unsupported NC words in threading move')
        end = tuple(end)
        self.position = end
        return Motion(
            context['id'],
            context['operation'],
            self.active.tool,
            Line(start, end),
            lead * self.units * self.rpm,
            'thread',
        )

    # Probing cycles. The moves come from the written blocks alone; only
    # attribution and the feature description come from the source event,
    # and every block must match one form below exactly.

    _PROBE_NUMBER = r'([+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+))'

    def _probe_block(self, lines, event):
        self.validate_initialized()
        if self.active is None or self.length is None or self.offset is None or self.tool_pending:
            raise ValueError('NC probing with unknown tool/length/offset')
        cycle = _plain_value(event['cycle'])
        covers = int(event['covers'])
        back_end = self.machine.dialect.probing
        if back_end is None:
            raise ValueError('this dialect declares no probing back end')
        tool = self.active.tool
        radius = dict(self.tool_radii)[tool]
        if (tool in self.probes) != (cycle['feature']['kind'] not in ('tool_length', 'tool_diameter')):
            raise ValueError('probing needs the probe active; tool setting a cutting tool')
        body = [line.strip().upper() for line in lines]
        if any(len(line) > 1024 or _INVALID_BLOCK.search(line) for line in body):
            raise ValueError('invalid NC physical block')
        reader = self._probe_g38_read if back_end == 'g38' else self._probe_inspection_plus_read
        moves, decoded = reader(body, cycle, radius)
        if len(moves) != covers:
            raise ValueError(f'the probing blocks decode to {len(moves)} moves, the cycle covers {covers}')
        self.cycle_queue = [('probe', kind, end, feed) for kind, end, feed in moves]
        return [Probe(decoded, covers)]

    @staticmethod
    def _probe_axes(feature):
        kind = feature['kind']
        if kind in ('surface', 'pocket', 'web'):
            return ({'x': 0, 'y': 1, 'z': 2}[feature['axis']],)
        if kind in ('outside_corner', 'inside_corner', 'bore', 'boss'):
            return (0, 1)
        return ()

    def _probe_g38_read(self, body, cycle, radius):
        """LinuxCNC G38.x probing blocks (see GCodePost._probe_g38)."""
        d = self.machine.dialect
        n = self._PROBE_NUMBER
        axis_of = {a: k for k, a in enumerate(d.axes)}
        unit = self.units
        letters = ''.join(d.axes)

        def coordinates(text, pos):
            words = re.findall(rf' ([{letters}]){n}', text)
            if ''.join(f' {a}{v}' for a, v in words) != text or len({a for a, _ in words}) != len(words) or not words:
                raise ValueError('invalid probing axis words')
            end = list(pos)
            for a, v in words:
                end[axis_of[a]] = float(v) * unit
            if tuple(end) == tuple(pos):
                raise ValueError('a probing move has zero length')
            return tuple(end)

        moves, touches, feeds = [], [], {'position': set(), 'measure': set(), 'return': set()}
        search = set()
        pos = tuple(self.position)
        labels = set(self.probe_labels)
        result = None
        i = 0
        while i < len(body):
            line = body[i]
            if result is not None:
                raise ValueError('nothing follows the stored probing result')
            m = re.fullmatch(rf'G38\.3((?: [{letters}]{n})+) {d.feed_word}{n}', line)
            if m:
                end = coordinates(m[1], pos)
                label = re.fullmatch(r'O([0-9]+) IF \[#5070 NE 0\]', body[i + 1] if i + 1 < len(body) else '')
                if (
                    label is None
                    or body[i + 2 : i + 4] != ['(ABORT, CAMLIB: PROTECTED PROBE MOVE OBSTRUCTED)', f'O{label[1]} ENDIF']
                    or label[1] in labels
                ):
                    raise ValueError('a protected probe move (G38.3) must stop the program when the probe trips')
                labels.add(label[1])
                feed = float(m[3]) * unit
                feeds['position'].add(feed)
                moves.append(('probe_position', end, feed))
                pos = end
                i += 4
                continue
            m = re.fullmatch(rf'G38\.2 ([{letters}]){n} {d.feed_word}{n}', line)
            if m:
                axis = axis_of[m[1]]
                target = float(m[2]) * unit
                err = re.fullmatch(
                    r'#<PROBE([0-9]+)> = \[#506([123]) ([+-]) ([0-9]+(?:\.[0-9]*)?|\.[0-9]+)\]',
                    body[i + 1] if i + 1 < len(body) else '',
                )
                if err is None or int(err[1]) != len(touches) + 1 or int(err[2]) != axis + 1:
                    raise ValueError('a measuring move (G38.2) is followed by its error against the expected contact')
                contact = (-1 if err[3] == '+' else 1) * float(err[4]) * unit
                direction = 1 if target > contact else -1
                reach = direction * (target - contact)
                if reach <= 0 or direction * (contact - pos[axis]) <= reach:
                    raise ValueError('the measuring move must start farther from the contact than its search')
                search.add(reach)
                feed = float(m[3]) * unit
                feeds['measure'].add(feed)
                near, end = list(pos), list(pos)
                near[axis] = contact - direction * reach
                end[axis] = contact
                moves += [('probe_measure', tuple(near), feed), ('probe_touch', tuple(end), feed)]
                touches.append((axis, direction))
                pos = tuple(end)
                i += 2
                continue
            m = re.fullmatch(rf'G1((?: [{letters}]{n})+) {d.feed_word}{n}', line)
            if m:
                end = coordinates(m[1], pos)
                feed = float(m[3]) * unit
                feeds['return'].add(feed)
                moves.append(('probe_return', end, feed))
                pos = end
                i += 1
                continue
            m = re.fullmatch(rf'G0((?: [{letters}]{n})+)', line)
            if m:
                moves.append(('rapid', coordinates(m[1], pos), None))
                pos = moves[-1][1]
                i += 1
                continue
            m = re.fullmatch(r'G10 L2 P([1-9])( .+)', line)
            if m:
                result = {'kind': 'work_offset', 'number': int(m[1])}
                used, axes = [], []
                base = 5201 + 20 * self.offset
                parts = re.findall(
                    r' ([A-Z])\[#([0-9]+) \+ (#<PROBE[0-9]+>|\[#<PROBE[0-9]+> \+ #<PROBE[0-9]+>\] / 2)\]', m[2]
                )
                if ''.join(f' {a}[#{p} + {e}]' for a, p, e in parts) != m[2]:
                    raise ValueError('unsupported work offset correction')
                for a, param, error in parts:
                    if a not in axis_of or int(param) != base + axis_of[a] or axis_of[a] in axes:
                        raise ValueError('a work offset correction adds each axis error to the active offset')
                    axis = axis_of[a]
                    refs = [int(r) for r in re.findall(r'#<PROBE([0-9]+)>', error)]
                    if any(r < 1 or r > len(touches) or touches[r - 1][0] != axis for r in refs):
                        raise ValueError('a work offset axis averages the touches along that axis')
                    if len(refs) == 2 and touches[refs[0] - 1][1] == touches[refs[1] - 1][1]:
                        raise ValueError('two touches averaged on one axis must face each other')
                    axes.append(axis)
                    used += refs
                if sorted(used) != list(range(1, len(touches) + 1)) or tuple(sorted(axes)) != self._probe_axes(
                    cycle['feature']
                ):
                    raise ValueError(f"the correction does not use every touch of the {cycle['feature']['kind']}")
                if any(
                    sum(1 for t in touches if t[0] == a)
                    != (2 if cycle['feature']['kind'] in ('bore', 'boss', 'pocket', 'web') else 1)
                    for a in axes
                ):
                    raise ValueError('wrong number of touches for the probed feature')
                i += 1
                continue
            m = re.fullmatch(rf'G10 L10 P([0-9]+) {d.axes[2]}\[#5422 - #<PROBE1>\]', line)
            if m:
                register = int(m[1])
                if (
                    touches != [(2, -1)]
                    or register != self.length
                    or body[i + 1 : i + 2] != [f'{d.code("length_on")} {d.length_word}{register}']
                ):
                    raise ValueError('a tool length is measured down onto the setter and reloaded (G43 H) at once')
                result = {'kind': 'tool_length', 'register': register}
                i += 2
                continue
            m = re.fullmatch(rf'G10 L1 P([0-9]+) R\[{n} \+ \[#<PROBE1> - #<PROBE2>\] / 2\]', line)
            if m:
                register = int(m[1])
                if touches != [(0, -1), (0, 1)] or register != self.length:
                    raise ValueError('a tool radius is measured from +X, then from -X, into the tool entry')
                if abs(float(m[2]) * unit - radius) > 0.5 * 10**-self.machine.decimals * unit + 1e-9:
                    raise ValueError("the stored tool radius starts from the tool's declared radius")
                result = {'kind': 'tool_radius', 'register': register}
                i += 1
                continue
            raise ValueError(f'unsupported block in a probing cycle: {line!r}')
        if result is None:
            raise ValueError('a probing cycle stores its result')
        self.probe_labels = frozenset(labels)
        return moves, self._probe_decoded(cycle, search, feeds, result)

    def _probe_decoded(self, cycle, search, feeds, result):
        def one(values, what):
            if len(values) > 1:
                raise ValueError(f'one {what} per probing cycle')
            return next(iter(values), None)

        decoded = dict(cycle)
        decoded['search_mm'] = one(search, 'search distance')
        decoded['result'] = result
        decoded['measure_feed_mm_min'] = one(feeds['measure'], 'measuring feed')
        decoded['return_feed_mm_min'] = one(feeds['return'], 'return feed')
        position = one(feeds['position'], 'protected positioning feed')
        if position is None:
            decoded.pop('position_feed_mm_min', None)
        else:
            decoded['position_feed_mm_min'] = position
        if (
            decoded['search_mm'] is None
            or decoded['measure_feed_mm_min'] is None
            or decoded['return_feed_mm_min'] is None
        ):
            raise ValueError('a probing cycle measures at least once and returns')
        return decoded

    def _probe_inspection_plus_read(self, body, cycle, radius):
        """Renishaw Inspection Plus macro calls (H-2000-6031), read from
        their words with the macros' documented motion: O9811 measures from
        its start along the axis of its X, Y or Z word toward that surface
        position and returns there; O9814 measures +X, -X, +Y, -Y from the
        bore centre; O9812 + and - along its axis from the centre; O9815 the
        Y wall, then the X wall, from its start, and returns there."""
        d = self.machine.dialect
        unit = self.units
        fast = d.probe_fast_feed_mm_min
        if d.probe_switching:
            if body[:1] != ['G65 P9832'] or body[-1:] != ['G65 P9833']:
                raise ValueError('this installation switches the probe on (O9832) and off (O9833) around a cycle')
            body = body[1:-1]
        moves, calls, feeds = [], [], {'position': set(), 'measure': set(), 'return': set()}
        search, offsets = set(), set()
        pos = tuple(self.position)
        position_feed = None

        def words(text, allowed, decimal):
            values = {}
            for word in text.split(' '):
                m = re.fullmatch(r'([A-Z])' + self._PROBE_NUMBER, word)
                if m is None or m[1] not in allowed or m[1] in values:
                    raise ValueError(f'unsupported Inspection Plus word {word!r}')
                if m[1] in decimal and '.' not in m[2]:
                    raise ValueError('Inspection Plus dimensional arguments need their decimal point')
                values[m[1]] = float(m[2])
            return values

        def touch(axis, contact, direction, s):
            nonlocal pos
            if direction * (contact - pos[axis]) <= s:
                raise ValueError('the measuring move must start farther from the surface than the overtravel')
            near, end = list(pos), list(pos)
            near[axis] = contact - direction * s
            end[axis] = contact
            measure = 0.6 * fast
            back = (0.6 if axis == 2 else 1) * fast
            feeds['measure'].add(measure)
            feeds['return'].add(back)
            moves.extend(
                [
                    ('probe_measure', tuple(near), measure),
                    ('probe_touch', tuple(end), measure),
                    ('probe_return', pos, back),
                ]
            )

        for line in body:
            m = re.fullmatch(r'G65 P(98[0-9][0-9])((?: \S+)*)', line)
            if m is None:
                raise ValueError(f'unsupported block in a probing cycle: {line!r}')
            macro, text = m[1], m[2].strip()
            if macro == '9810':
                values = words(text, set(d.axes) | {d.feed_word}, set(d.axes) | {d.feed_word})
                if d.feed_word in values:
                    position_feed = values.pop(d.feed_word) * unit
                if position_feed is None or not values:
                    raise ValueError('O9810 needs a target and its feed')
                end = list(pos)
                for a, v in values.items():
                    end[d.axes.index(a)] = v * unit
                if tuple(end) == pos:
                    raise ValueError('a probing move has zero length')
                feeds['position'].add(position_feed)
                moves.append(('probe_position', tuple(end), position_feed))
                pos = tuple(end)
                continue
            values = words(text, set(d.axes) | {'D', 'S', 'Q'}, set(d.axes) | {'D', 'Q'})
            if 'S' not in values or 'Q' not in values or values['S'] != int(values['S']) or not 1 <= values['S'] <= 6:
                raise ValueError(
                    'camlib Inspection Plus calls correct work offset S1..S6 with an explicit overtravel Q'
                )
            offsets.add(int(values.pop('S')))
            s = values.pop('Q') * unit
            if not s > 0:
                raise ValueError('the overtravel Q must be positive')
            search.add(s)
            start = pos
            axes = {d.axes.index(a): v * unit for a, v in values.items() if a in d.axes}
            if macro == '9811' and len(axes) == 1 and 'D' not in values:
                ((axis, surface),) = axes.items()
                if axis == 2:
                    if surface >= pos[2]:
                        raise ValueError('O9811 Z measures down onto a surface below the probe')
                    touch(2, surface, -1, s)
                else:
                    direction = 1 if surface > pos[axis] else -1
                    touch(axis, surface - direction * radius, direction, s)
                calls.append(('9811', axis))
            elif macro == '9814' and set(values) == {'D'}:
                reach = values['D'] * unit / 2 - radius
                for axis, direction in ((0, 1), (0, -1), (1, 1), (1, -1)):
                    touch(axis, start[axis] + direction * reach, direction, s)
                calls.append(('9814', None))
            elif macro == '9812' and len(axes) == 1 and 'D' not in values and 2 not in axes:
                ((axis, width),) = axes.items()
                for direction in (1, -1):
                    touch(axis, start[axis] + direction * (width / 2 - radius), direction, s)
                calls.append(('9812', axis))
            elif macro == '9815' and set(axes) == {0, 1} and 'D' not in values:
                for axis in (1, 0):
                    direction = 1 if axes[axis] > start[axis] else -1
                    touch(axis, axes[axis] - direction * radius, direction, s)
                calls.append(('9815', None))
            else:
                raise ValueError(f'G65 P{macro} {text} is not an Inspection Plus call camlib models')
        feature = cycle['feature']
        kind = feature['kind']
        axis = {'x': 0, 'y': 1, 'z': 2}.get(feature.get('axis'))
        expected = {
            'surface': [('9811', axis)],
            'outside_corner': [('9811', 1), ('9811', 0)],
            'inside_corner': [('9815', None)],
            'bore': [('9814', None)],
            'pocket': [('9812', axis)],
        }.get(kind)
        if calls != expected:
            raise ValueError(f'these Inspection Plus calls do not measure a {kind}')
        if len(offsets) != 1:
            raise ValueError('one work offset per probing cycle')
        result = {'kind': 'work_offset', 'number': offsets.pop()}
        return moves, self._probe_decoded(cycle, search, feeds, result)

    def _activate(self, number):
        if self.rpm != 0:
            raise ValueError('stop spindle before selecting tool')
        choices = [t for t in self.machine.tools if t.number == number]
        old = self.active
        self.active = next((t for t in choices if t.length_register == 1), choices[0] if choices else None)
        if self.active is None:
            raise ValueError('NC tool absent from machine table')
        if self.machine.tool_change_position_mode == 'preserve_spindle' and old is not None:
            # The tool is changed where the spindle stands (LinuxCNC M6
            # without a configured tool-change move, M-code reference
            # "M6": "If configured in the INI file some axis positions may
            # move when a M6 is issued"): the gauge line stays, the tip moves
            # by the gauge-length difference. The first tool starts at the
            # program's declared position.
            x, y, z = self.position
            self.position = (x, y, z + (old.gauge_length_mm - self.active.gauge_length_mm))
        regroup = False
        if (
            self.machine.tool_change_position_mode == 'preserve_carriage'
            and old is not None
            and self.machine.tool_change_tip_within_mm is not None
        ):
            # The same T word on a machine that states only a bound for its
            # tool post (#421): the carriage stays and the new tool's point
            # is somewhere within tool_change_tip_within_mm of where the old
            # one's was. Nothing more is known until the next block, which
            # must be the regroup rapid to the start position
            # (_read_regroup). No offset is read. The first tool starts at
            # the program's declared position.
            regroup = True
        elif self.machine.tool_change_position_mode == 'preserve_carriage' and old is not None:
            # A lathe T word that only applies the new offset (#416): the
            # carriage stays, so the controlled point moves by the new
            # tool's offset from the carriage reference minus the old one's
            # (the stream's expression, in its order: they agree exactly).
            # The first tool starts at the program's declared position.
            x, y, z = self.position
            a, b = old.carriage_to_tip_mm, self.active.carriage_to_tip_mm
            self.position = (x - a[0] + b[0], y, z - a[1] + b[1])
        if self.machine.tool_change_position_mode == 'table':
            self.position = tuple(self.active.position_after_mm)
        elif self.machine.tool_change_position_mode == 'z_home':
            # M6 sends the spindle to machine Z home; XY stays.
            m = self.machine
            gauge_z = m.tool_change_home_z_mm - m.work_to_machine.origin_mm[2]
            self.position = (self.position[0], self.position[1], gauge_z - self.active.gauge_length_mm)
        self.length = None
        self.tool_pending = True
        return regroup

    def _length(self, number):
        if self.active is None:
            raise ValueError('NC length without active tool')
        if self.machine.dialect.length_activation == 'tool_edge':
            edge = next(
                (t for t in self.machine.tools if t.number == self.active.number and t.length_register == number), None
            )
            if edge is None:
                raise ValueError('NC cutting edge absent from active tool table')
            self.active = edge
            # The table is an explicit pose premise after this tool/edge selection.
            if self.machine.tool_change_position_mode == 'table':
                self.position = tuple(edge.position_after_mm)
        elif number != self.active.length_register or not self.tool_pending:
            raise ValueError('NC tool/length register differs from configured table')
        self.length = int(number)
        self.tool_pending = False
        self.ready.add('length')
        t = self.active
        return ToolChange(t.tool, t.number, int(number), tuple(self.position))


class NativeGCodeDecoder(GCodeDecoder):
    """Same declared Python control model with immutable native motion-word decoding.

    The accelerator reads actual text/position/modes, never expected geometry.
    Custom language decoders can still subclass/use the reference GCodeDecoder.
    """

    version = 'configured_motion_native_v1'

    def __init__(self, machine, program):
        super().__init__(machine, program)
        dialect = asdict(machine.dialect)
        self._motion_decoder = native.MotionDecoder(
            _json(
                {
                    key: dialect[key]
                    for key in (
                        'commands',
                        'axes',
                        'centers',
                        'feed_word',
                        'parentheses_comments',
                        'radius_tolerance_mm',
                        'radius_relative_tolerance',
                        'arc_word_mismatch_mm',
                    )
                }
            )
        )

    def read_line(self, line, context=None):
        if (
            self.rules is not self._compiled_rules
            or self.tap_return is not None
            or self.cycle_active
            or self.machine.dialect.x_diameter
            or self.feed_rev is not None
            or self.regroup_pending
        ):
            return super().read_line(line, context)
        if self.ended:
            raise ValueError('NC after program end')
        decoded = self._motion_decoder.decode(line, self.position, self.units, self.plane)
        if decoded is None:
            return super().read_line(line, context)
        self.validate_initialized()
        if context is None or self.active is None or self.length is None or self.offset is None or self.tool_pending:
            raise ValueError('NC motion with unknown attribution/tool/length/offset')
        kind, end, center, sweep, feed, rapid = decoded
        if kind == 0 and tuple(end) == tuple(self.position):
            return []
        curve = (
            Line(self.position, end)
            if kind == 0
            else (Arc if kind == 1 else Helix)(self.position, end, center, sweep, self.plane)
        )
        motion = Motion(
            context['id'], context['operation'], self.active.tool, curve, feed, _kind(rapid, context['kind'])
        )
        self.position = end
        return [motion]


def _is_closed_curve(event):
    """Whether a source event is an arc or helix whose start and end coincide
    in its plane (a full turn)."""
    if not _is_curve(event):
        return False
    curve = _event_data(event)['motion']['curve']
    u, v = {'xy': (0, 1), 'xz': (0, 2), 'yz': (1, 2)}[curve['plane']]
    return curve['start'][u] == curve['end'][u] and curve['start'][v] == curve['end'][v]


def _cycle_covers(event):
    """How many following events a canned cycle or probing cycle event
    covers (None: not a cycle)."""
    data = _event_data(event)
    if isinstance(data, dict) and data.get('kind') in ('cycle', 'probe'):
        return int(data['covers'])
    return None


def _context(event):
    """What a decoder may read from the source event: a motion's
    attribution, or a probing cycle's description (the moves come from the
    written blocks)."""
    if event['kind'] == 'motion':
        return {k: event['motion'][k] for k in ('id', 'operation', 'kind')}
    if event['kind'] == 'probe':
        return {'probe': event}
    if event['kind'] == 'beam_mark':
        # A machine that marks by power alone (beam_mark='power') writes no
        # word that tells a marking beam from a cutting one.
        return {'beam_mark': True}
    return None


def _is_curve(event):
    """Whether a source event is an arc or helix motion (in any accepted
    form: typed, an event dict, or a native Motion body)."""
    data = _event_data(event)
    return (
        isinstance(data, dict) and data.get('kind') == 'motion' and data['motion']['curve']['kind'] in ('arc', 'helix')
    )


def _held_json(held):
    """The decoder's held blocks (``GCodeDecoder.held``) for the native
    session, or None when it held none."""
    return _json([bool(h) for h in held]) if any(held) else None


def _held_blocks_json(held):
    """``_held_json`` for each event's blocks."""
    return _json([[bool(h) for h in block] for block in held]) if any(any(b) for b in held) else None


def _tangent(curve, end):
    if isinstance(curve, Line):
        dx, dy = curve.end[0] - curve.start[0], curve.end[1] - curve.start[1]
        n = math.hypot(dx, dy)
        if n == 0:
            raise ValueError('a compensated move of zero length')
        return dx / n, dy / n
    p = curve.end if end else curve.start
    rx, ry = p[0] - curve.center[0], p[1] - curve.center[1]
    n = math.hypot(rx, ry)
    sign = 1 if curve.sweep_rad > 0 else -1
    return -ry / n * sign, rx / n * sign


def _carrier(curve, k):
    """The curve's line or circle moved by ``k`` along its left normal."""
    if isinstance(curve, Line):
        tx, ty = _tangent(curve, False)
        return ('line', (curve.start[0] - k * ty, curve.start[1] + k * tx), (tx, ty))
    rho = math.hypot(curve.start[0] - curve.center[0], curve.start[1] - curve.center[1])
    radius = rho - (1 if curve.sweep_rad > 0 else -1) * k
    if radius <= 1e-6:
        raise ValueError(
            f'a compensated arc of radius {rho:.4f} mm cannot be written {abs(k):.4f} mm to its part side '
            '(it is tighter than half the kerf)'
        )
    return ('circle', (curve.center[0], curve.center[1]), radius)


def _meet(a, b):
    if a[0] == 'circle' and b[0] == 'line':
        a, b = b, a
    if a[0] == 'line' and b[0] == 'line':
        (p, d), (q, e) = a[1:], b[1:]
        den = d[0] * e[1] - d[1] * e[0]
        if abs(den) < 1e-14:
            return []
        t = ((q[0] - p[0]) * e[1] - (q[1] - p[1]) * e[0]) / den
        return [(p[0] + t * d[0], p[1] + t * d[1])]
    if a[0] == 'line':
        (p, d), (c, r) = a[1:], b[1:]
        t = (c[0] - p[0]) * d[0] + (c[1] - p[1]) * d[1]
        foot = (p[0] + t * d[0], p[1] + t * d[1])
        h = math.hypot(foot[0] - c[0], foot[1] - c[1])
        if h > r:
            return []
        w = math.sqrt(max(r * r - h * h, 0))
        return [(foot[0] - w * d[0], foot[1] - w * d[1]), (foot[0] + w * d[0], foot[1] + w * d[1])]
    (c1, r1), (c2, r2) = a[1:], b[1:]
    dd = math.hypot(c2[0] - c1[0], c2[1] - c1[1])
    if dd < 1e-12 or dd > r1 + r2 or dd < abs(r1 - r2):
        return []
    x = (r1 * r1 - r2 * r2 + dd * dd) / (2 * dd)
    h = math.sqrt(max(r1 * r1 - x * x, 0))
    ux, uy = (c2[0] - c1[0]) / dd, (c2[1] - c1[1]) / dd
    mx, my = c1[0] + x * ux, c1[1] + x * uy
    return [(mx - h * uy, my + h * ux), (mx + h * uy, my - h * ux)]


def _wrap(a):
    a = math.fmod(a, math.tau)
    if a <= -math.pi:
        a += math.tau
    elif a > math.pi:
        a -= math.tau
    return a


def written_path(curves, side, amount_mm):
    """What a post writes for one stretch of ``CutterCompensation(side,
    amount_mm=...)``: the tool-center ``curves`` (the entry move, the
    compensated moves, the cancel move) offset back by ``amount_mm`` to the
    other side, so that a controller offsetting the written path by the
    amount to ``side`` runs them.

    Each compensated move is moved to its part side; where two meet at a
    corner they are joined at their intersection (extended outside the
    turn, trimmed inside it), and where they meet tangent at their common
    point. The entry move starts, and the cancel move ends, where the tool
    center is (compensation is off there). Raises where the part side
    cannot be formed. The decoders check the result independently: they
    replay the controller's offset of what was written."""
    if side not in ('left', 'right') or not (math.isfinite(amount_mm) and amount_mm > 0):
        raise ValueError('controller compensation needs a side and a positive amount')
    if len(curves) < 3 or not isinstance(curves[0], Line) or not isinstance(curves[-1], Line):
        raise ValueError('controller compensation turns on and off over straight moves around the compensated ones')
    k = -(1 if side == 'left' else -1) * amount_mm
    z = curves[0].start[2]
    moves = curves[1:-1]
    if any(isinstance(c, Helix) or c.start[2] != z or c.end[2] != z for c in curves):
        raise ValueError('controller compensation offsets XY moves at one height only')
    carriers = [_carrier(c, k) for c in moves]

    def beside(curve, end):
        tx, ty = _tangent(curve, end)
        p = curve.end if end else curve.start
        return (p[0] - k * ty, p[1] + k * tx), (-ty * math.copysign(1, k), tx * math.copysign(1, k))

    joints = [beside(moves[0], False)[0]]
    for i in range(len(moves) - 1):
        a, b = moves[i], moves[i + 1]
        (pa, na), (pb, nb) = beside(a, True), beside(b, False)
        ta, tb = _tangent(a, True), _tangent(b, False)
        turn = math.atan2(ta[0] * tb[1] - ta[1] * tb[0], ta[0] * tb[0] + ta[1] * tb[1])
        if abs(turn) <= 1e-7:
            joints.append(((pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2))
            continue
        if abs(turn) > math.pi - 1e-6:
            raise ValueError(f'the compensated path reverses at {a.end[:2]}: its part side cannot be written')
        mx, my = na[0] + nb[0], na[1] + nb[1]
        m = math.hypot(mx, my)
        reach = abs(k) / math.cos(turn / 2)
        expected = (a.end[0] + reach * mx / m, a.end[1] + reach * my / m) if m > 0 else pa
        window = 4 * abs(k) * abs(math.tan(turn / 2)) + 1e-6
        found = [p for p in _meet(carriers[i], carriers[i + 1]) if math.dist(p, expected) <= window]
        if not found:
            raise ValueError(
                f'the part side of the compensated path does not meet at ({a.end[0]:.4f}, {a.end[1]:.4f}): '
                'it cannot be written for the controller to offset'
            )
        joints.append(min(found, key=lambda p: math.dist(p, expected)))
    joints.append(beside(moves[-1], True)[0])
    out = [Line(curves[0].start, (*joints[0], z))]
    for i, c in enumerate(moves):
        a, b = joints[i], joints[i + 1]
        if isinstance(c, Line):
            if (b[0] - a[0]) * (c.end[0] - c.start[0]) + (b[1] - a[1]) * (c.end[1] - c.start[1]) <= 0:
                raise ValueError(
                    f'the part side of the compensated move from {c.start[:2]} to {c.end[:2]} is trimmed away '
                    'by its corners: it cannot be written for the controller to offset'
                )
            out.append(Line((*a, z), (*b, z)))
        else:
            cx, cy = c.center[0], c.center[1]

            def angle(p):
                return math.atan2(p[1] - cy, p[0] - cx)

            sweep = c.sweep_rad + _wrap(angle(b) - angle(c.end)) - _wrap(angle(a) - angle(c.start))
            if sweep * c.sweep_rad <= 0 or abs(sweep) >= math.tau:
                raise ValueError(
                    f'the part side of the compensated arc from {c.start[:2]} to {c.end[:2]} is trimmed away '
                    'by its corners: it cannot be written for the controller to offset'
                )
            out.append(Arc((*a, z), (*b, z), (cx, cy, z), sweep, c.plane))
    out.append(Line((*joints[-1], z), curves[-1].end))
    return out


def _control_start(event):
    """Whether a source event turns on controller compensation by a whole
    amount (a compensated stretch starts)."""
    data = _event_data(event)
    return (
        isinstance(data, dict)
        and data.get('kind') == 'cutter_compensation'
        and data.get('amount_mm') is not None
        and data.get('side') != 'off'
    )


def _setup_tolerance(value):
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError('setup_tolerance_mm must be finite and in 1e-9..=0.1')
    value = float(value)
    if not math.isfinite(value) or not 1e-9 <= value <= 0.1:
        raise ValueError('setup_tolerance_mm must be finite and in 1e-9..=0.1')
    return value


class PostEngine:
    """Owns one run, bounded atomic batches and separately owned post/decoder state.

    ``setup_tolerance_mm``, when given (for turning setups, ``TurningSetup.tolerance_mm``),
    bounds circular word selection and chord lowering to
    ``min(machine.tolerance_mm, setup_tolerance_mm)`` without changing
    ``machine.tolerance_mm`` for position matching, output comparison or other
    machine checks.
    """

    def __init__(self, machine, post=GCodePost, *, decoder=NativeGCodeDecoder, lowering=None, setup_tolerance_mm=None):
        self.machine = machine
        self.lowering = lowering
        self.setup_tolerance_mm = _setup_tolerance(setup_tolerance_mm)
        # Named pairs (including Haas NGC and Carvera) use the same contract
        # below; a declared machine never silently selects the default pair.
        # Started source events not yet fully checked, oldest first.
        self._sources = []
        # Lowered runs: count of source arcs/helices by output form and reason.
        self.arc_output = dict(native=0, lines_policy=0, lines_machine=0, lines_precision=0)
        self.post = post(machine) if isinstance(post, type) else deepcopy(post, {id(machine): machine})
        if self.post.machine != machine:
            raise ValueError('post uses a different machine definition')
        self.post.machine = machine
        controller = machine.to_dict().get('controller')
        if controller is not None and (
            not isinstance(controller, dict) or not isinstance(controller.get('name'), str) or not controller['name']
        ):
            raise ValueError('machine controller requires a named controller object')
        declared = None if controller is None else controller['name']
        if declared != getattr(self.post, 'controller_name', None) or declared != getattr(
            decoder, 'controller_name', None
        ):
            raise ValueError(
                f"machine controller {declared!r} requires matching post and decoder: "
                "pass its post= and decoder= classes explicitly (their controller_name must match), "
                "or use an undeclared Machine for the default post"
            )
        self.decoder_type = decoder
        self.decoder = None
        self._session = None
        self.finished = False

    def begin(self, program, *, run_id=None, cancel=None):
        if self._session is not None:
            raise ValueError('post engine already begun')
        m = self.machine
        if program.frame != m.frame:
            raise ValueError('program and machine work frame differ')
        if any(
            not any(t.id == s.tool and t.gauge_length_mm == s.gauge_length_mm for s in m.tools) for t in program.tools
        ):
            raise ValueError('machine tool table does not match program assemblies/lengths')
        post = deepcopy(self.post, _machine_memo(m))
        decoder = self.decoder_type(m, program)
        post.geometry_tolerance_mm = program.tolerance_mm
        post.setup_tolerance_mm = self.setup_tolerance_mm
        lowering = self.lowering
        if lowering is not None and self.setup_tolerance_mm is not None and self.setup_tolerance_mm < m.tolerance_mm:
            if (
                isinstance(lowering.chord_tolerance_mm, bool)
                or not isinstance(lowering.chord_tolerance_mm, (int, float))
                or not math.isfinite(lowering.chord_tolerance_mm)
                or not 0 < lowering.chord_tolerance_mm <= m.tolerance_mm / 2
            ):
                raise ValueError('chord_tolerance_mm must be positive and at most half the output tolerance_mm')
            cap = self.setup_tolerance_mm / 2
            if lowering.chord_tolerance_mm > cap:
                lowering = replace(lowering, chord_tolerance_mm=cap)
        lines = post._call('on_begin', replace(program, events=()), limit=32)
        actions = decoder.read(lines)
        if decoder.ended or any(
            not isinstance(a, (Spindle, Coolant))
            or (isinstance(a, Spindle) and a.rpm != 0)
            or (isinstance(a, Coolant) and a.mode != 'off')
            for a in actions
        ):
            raise ValueError('initialization must not move/select tools or change source setup')
        decoder.validate_initialized()
        definition = dict(
            machine=m.to_dict(),
            post=type(post).__module__ + '.' + type(post).__qualname__,
            post_version=post.version,
            decoder=self.decoder_type.__module__ + '.' + self.decoder_type.__qualname__,
            decoder_version=decoder.version,
        )
        settings = dict(
            capabilities=m.capabilities(),
            tolerance_mm=m.tolerance_mm,
            feed_tolerance_mm_min=m.feed_tolerance_mm_min,
            traverse_feed_mm_min=m.traverse_feed_mm_min,
            work_to_machine=asdict(m.work_to_machine),
            tip_travel_mm=m.tip_travel_mm,
            definition=definition,
            run_id=run_id or uuid.uuid4().hex,
            decoded_initial_position_mm=decoder.position,
            lowering=asdict(lowering) if lowering is not None else None,
        )
        for key in ('max_normal_accel_mm_s2', 'max_axis_feed_mm_min', 'gauge_travel_mm', 'tool_change_tip_within_mm'):
            if getattr(m, key) is not None:
                settings[key] = getattr(m, key)
        if getattr(m, 'compensation_unwritten', False):
            # Declared by the machine's owner: its controller applies a
            # whole compensation amount from its own setup, with no word.
            settings['compensation_unwritten'] = True
        if m.schedule_post_feeds:
            from .dynamics import _settings

            scheduling = _settings(m, True)
            scheduling['policy']['junction_mode'] = 'exact_stop'
            settings['motion_scheduling'] = scheduling
        session = native.IntentSession(
            _json(replace(program, events=()).to_dict()),
            _json(settings),
            _json(lines),
            _held_json(decoder.held),
            self.setup_tolerance_mm,
        )
        session.check_cancel(cancel)
        first = Chunk(session.take_begin())
        data = first.data
        data['definition'] = definition
        first = Chunk(_json(data).encode())
        self._session = session
        self.post = post
        self.decoder = decoder
        self.lowering = lowering
        return first

    @property
    def position_mm(self):
        if self.decoder is None:
            raise ValueError('begin engine first')
        return self.decoder.position

    @property
    def pending(self):
        return self._session is not None and self._session.has_pending()

    def _clone_decoder(self):
        memo = _machine_memo(self.machine)
        rules = getattr(self.decoder, '_compiled_rules', None)
        if isinstance(rules, MappingProxyType):
            memo[id(rules)] = rules
        return deepcopy(self.decoder, memo)

    def _default_motions(self, post, decoder):
        """Native formatter/decoder for unmodified default post and decoder
        classes (same output, decoded independently); None otherwise."""
        P, D = type(post), type(decoder)
        if (
            self.machine.schedule_post_feeds
            or self.machine.traverse_feed_mm_min is not None
            or (self.setup_tolerance_mm is not None and self.setup_tolerance_mm < self.machine.tolerance_mm)
            # A lathe's moves are written without Y words (`on_motion`).
            or (isinstance(post, GCodePost) and post._lathe())
            or self.machine.dialect.x_diameter
            or any(
                getattr(P, name) is not getattr(GCodePost, name)
                for name in ('on_motion', 'circular_values', 'words', 'number', 'word', 'emit', 'tap', '_call')
            )
            or any(
                getattr(D, name) is not getattr(NativeGCodeDecoder, name)
                for name in ('read', 'read_line', '_motion', 'validate_initialized')
            )
            or decoder.rules is not decoder._compiled_rules
        ):
            return None
        native_post = self.__dict__.get('_native_default')
        if native_post is None:
            d = self.machine.dialect
            config = asdict(d)
            native_post = native.DefaultMotionPost(
                _json(
                    dict(
                        decoder={
                            key: config[key]
                            for key in (
                                'commands',
                                'axes',
                                'centers',
                                'feed_word',
                                'parentheses_comments',
                                'radius_tolerance_mm',
                                'radius_relative_tolerance',
                                'arc_word_mismatch_mm',
                            )
                        },
                        codes={c.effect: c.code for c in d.commands},
                        allowed_planes=list(self.machine.planes),
                        unit=25.4 if self.machine.output_units == 'inch' else 1,
                        decimals=self.machine.decimals,
                        geometry_tolerance=post.geometry_tolerance_mm,
                        output_tolerance=self.machine.tolerance_mm,
                        max_sweep_rad=self.machine.max_sweep_rad,
                    )
                )
            )
            self._native_default = native_post
        return native_post

    @staticmethod
    def _track_operation(post, events, idx, event):
        kind = event['kind']
        if kind == 'motion':
            post._operation = event['motion']['operation']
        elif kind == 'cycle' or (kind == 'dwell' and getattr(post, '_operation', None) is None):
            for later in events[idx + 1 :]:
                if later['kind'] == 'motion':
                    post._operation = later['motion']['operation']
                    break

    def _format(self, events, originals, ranges, cancel, renumber=False):
        """renumber: a lowered batch's motion ids follow the decoded motions
        so far (a segment that rounds to no move takes no id), as the
        checker numbers them."""
        post = deepcopy(self.post, _machine_memo(self.machine))
        decoder = self._clone_decoder()
        blocks = []
        actual = []
        effects = []
        held = []
        fast = self._default_motions(post, decoder)
        if fast is not None:
            return self._format_default(fast, post, decoder, events, originals, ranges, cancel, renumber)
        next_id = None
        for idx, (event, original, interval) in enumerate(zip(events, originals, ranges)):
            self._session.check_cancel(cancel)
            kind = event['kind']
            if renumber and kind == 'motion':
                next_id = event['motion']['id'] if next_id is None else next_id
                event = dict(event, motion=dict(event['motion'], id=next_id))
            typed = _typed(event) if self.lowering is not None or self.machine.schedule_post_feeds else original
            if (
                isinstance(typed, Motion)
                and typed.kind in ('rapid', 'shift')
                and typed.feed_mm_min is None
                and self.machine.traverse_feed_mm_min is not None
            ):
                typed = replace(typed, feed_mm_min=self.machine.traverse_feed_mm_min)
            self._track_operation(post, events, idx, event)
            post.position_mm = decoder.position
            post.source_event = _typed(original) if isinstance(original, dict) else original
            post.source_fraction = interval if kind == 'motion' else None
            name = 'on_' + ('motion' if kind == 'motion' else kind)
            placed = post._placed
            block = post._call(name, typed)
            if post.machine is not self.machine:
                raise ValueError('hook changed the machine definition')
            context = _context(event)
            decoded = decoder.read(block, context)
            if decoder.ended or decoder.tool_pending:
                raise ValueError('event ended program or left a partial tool transition')
            # The post keeps placed axes as the machine check reads the
            # blocks: those the decoder held command no axis.
            post._hold_placed(name, placed, decoder.held)
            if renumber and kind == 'motion' and any(isinstance(e, Motion) for e in decoded):
                next_id += 1
            # Own immutable snapshots before releasing the GIL in native checking.
            owned = [_typed(e.to_dict()) for e in decoded]
            blocks.append(block)
            actual.append([e.to_dict() for e in owned])
            held.append(list(decoder.held))
            effects.extend(owned)
        return post, decoder, blocks, actual, tuple(effects), held

    def _format_default(self, fast, post, decoder, events, originals, ranges, cancel, renumber=False):
        """As _format, with runs of non-tapping motions formatted and decoded
        natively; other events use the Python hooks."""
        blocks = []
        actual = []
        effects = []
        held = []
        next_id = None
        i = 0
        while i < len(events):
            self._session.check_cancel(cancel)
            j = i
            while (
                j < len(events)
                and events[j]['kind'] == 'motion'
                and events[j]['motion']['kind'] not in ('tap', 'thread')
            ):
                j += 1
            if (
                j > i
                and decoder.tap_return is None
                and not decoder.cycle_active
                and decoder.feed_rev is None
                and not getattr(post, '_feed_rev', None)
                and not getattr(post, '_cycle_open', False)
                and not decoder.cycle_queue
                and not getattr(post, '_pending_compensation', None)
            ):
                decoder.validate_initialized()
                if decoder.active is None or decoder.length is None or decoder.offset is None or decoder.tool_pending:
                    raise ValueError('NC motion with unknown attribution/tool/length/offset')
                lines, decoded, position, plane, placed = fast.motions(
                    _json([e['motion'] for e in events[i:j]]),
                    decoder.position,
                    decoder.units,
                    decoder.plane,
                    tuple(post._placed),
                )
                # The native batch wrote these motions' axis words (on_motion
                # leaves out the words of axes the controller placed).
                post._placed = tuple(placed)
                for event, block, words in zip(events[i:j], lines, decoded):
                    blocks.append(block)
                    held.append([])
                    if renumber and next_id is None:
                        next_id = event['motion']['id']
                    if words is None:
                        actual.append([])
                        continue
                    (kind, end, center, sweep, feed, rapid), arc_plane = words
                    m = event['motion']
                    if renumber:
                        m = dict(m, id=next_id)
                        next_id += 1
                    start = decoder.position
                    curve = (
                        Line(start, end)
                        if kind == 0
                        else (Arc if kind == 1 else Helix)(start, end, center, sweep, arc_plane)
                    )
                    motion = Motion(m['id'], m['operation'], decoder.active.tool, curve, feed, _kind(rapid, m['kind']))
                    decoder.position = end
                    actual.append([motion.to_dict()])
                    effects.append(motion)
                decoder.position = position
                decoder.plane = plane
                if plane is not None:
                    decoder.ready.add('plane')
                    # The native batch wrote the plane codes: keep the post's
                    # plane in step (later hooks select a plane only when it
                    # changes; canned cycles select G17 from it, #183).
                    post._plane = plane
                post._operation = events[j - 1]['motion']['operation']
                i = j
                continue
            # One event through the Python hooks.
            event, original, interval = events[i], originals[i], ranges[i]
            kind = event['kind']
            if renumber and kind == 'motion':
                next_id = event['motion']['id'] if next_id is None else next_id
                event = dict(event, motion=dict(event['motion'], id=next_id))
            typed = _typed(event) if self.lowering is not None or self.machine.schedule_post_feeds else original
            self._track_operation(post, events, i, event)
            post.position_mm = decoder.position
            post.source_event = _typed(original) if isinstance(original, dict) else original
            post.source_fraction = interval if kind == 'motion' else None
            name = 'on_' + ('motion' if kind == 'motion' else kind)
            placed = post._placed
            block = post._call(name, typed)
            if post.machine is not self.machine:
                raise ValueError('hook changed the machine definition')
            context = _context(event)
            decoded = decoder.read(block, context)
            if decoder.ended or decoder.tool_pending:
                raise ValueError('event ended program or left a partial tool transition')
            post._hold_placed(name, placed, decoder.held)
            if renumber and kind == 'motion' and any(isinstance(e, Motion) for e in decoded):
                next_id += 1
            owned = [_typed(e.to_dict()) for e in decoded]
            blocks.append(block)
            actual.append([e.to_dict() for e in owned])
            held.append(list(decoder.held))
            effects.extend(owned)
            i += 1
        return post, decoder, blocks, actual, tuple(effects), held

    @staticmethod
    def _checked_chunk(raw, blocks, effects):
        # Called only after native validation/commit. Snapshot from the exact event
        # records submitted to the checker, not from source geometry or arbitrary
        # custom decoder objects; raw proof metadata remains authoritative/available.
        out = Chunk(raw)
        out.__dict__['text'] = ''.join(line + '\n' for block in blocks for line in block)
        out.__dict__['events'] = effects
        out.__dict__['motions'] = tuple(e for e in effects if isinstance(e, Motion))
        return out

    def consume(self, events, *, cancel=None):
        """Direct mode only: one bounded source batch produces one chunk."""
        if self._session is None or self.finished:
            raise ValueError('generic post lifecycle: begin/finish')
        if self.lowering is not None:
            raise ValueError('lowering uses start/drain or consume_events')
        self._session.check_cancel(cancel)
        events = _batch(events)
        source = [_event_data(e) for e in events]
        fast = self._default_motions(self.post, self.decoder)
        d = self.decoder
        if (
            fast is not None
            and source
            and d.tap_return is None
            and not d.cycle_active
            and not getattr(self.post, '_cycle_open', False)
            and not d.cycle_queue
            and all(e['kind'] == 'motion' and e['motion']['kind'] != 'tap' for e in source)
        ):
            # Default post: one native call formats, decodes and checks the batch.
            d.validate_initialized()
            if d.active is None or d.length is None or d.offset is None or d.tool_pending:
                raise ValueError('NC motion with unknown attribution/tool/length/offset')
            raw, position, plane, placed = self._session.consume_default(
                _json(source), fast, d.position, d.units, d.plane, d.active.tool, tuple(self.post._placed), cancel
            )
            d.position, d.plane = tuple(position), plane
            self.post._placed = tuple(placed)
            if plane is not None:
                d.ready.add('plane')
                # As in _format_default: the post's plane follows the batch.
                self.post._plane = plane
            self.post._operation = source[-1]['motion']['operation']
            return Chunk(raw)
        originals = [
            e
            if isinstance(
                e,
                (
                    Motion,
                    ToolChange,
                    WorkOffset,
                    Spindle,
                    Coolant,
                    Stop,
                    Dwell,
                    Cycle,
                    CutterCompensation,
                    SpindleOrient,
                    Beam,
                    BeamMark,
                    BeamStart,
                    HeightControl,
                    SurfaceSpeed,
                    FeedPerRev,
                    Probe,
                ),
            )
            else _typed(d)
            for e, d in zip(events, source)
        ]
        prepared = (
            json.loads(self._session.preview_source(_json(source), cancel))
            if self.machine.schedule_post_feeds
            else source
        )
        post, decoder, blocks, actual, effects, held = self._format(
            prepared, originals, [(0.0, 1.0)] * len(source), cancel
        )
        out = self._checked_chunk(
            self._session.consume(_json(source), _json(actual), _json(blocks), cancel, _held_blocks_json(held)),
            blocks,
            effects,
        )
        self.post = post
        self.decoder = decoder
        return out

    def start(self, event, *, cancel=None):
        """Accept one original source event; no expanded motion list is retained.
        Drain the pending source first."""
        if self.pending:
            raise ValueError('drain pending source before start/finish')
        self._start(event, cancel=cancel)

    def _start(self, event, *, cancel=None):
        """Start a source event, queued behind any pending ones."""
        if self._session is None or self.finished:
            raise ValueError('generic start lifecycle')
        source = _event_data(event)
        # The typed event only where it is read: an arc's output form here,
        # the hooks' source_event when formatted (typed lazily there).
        original = _typed(source) if _is_curve(source) else source
        reason = self._arc_output(original)
        self._session.start(_json(source), cancel, reason == 'native')
        if reason is not None:
            self.arc_output[reason] += 1
        self._sources.append(original)

    def _start_many(self, events, *, cancel=None):
        """_start for several events in one native call (all or none); on an
        error they are started one by one, so the error names its event."""
        if len(events) == 1:
            self._start(events[0], cancel=cancel)
            return
        if self._session is None or self.finished:
            raise ValueError('generic start lifecycle')
        sources, originals, reasons = [], [], []
        for event in events:
            source = _event_data(event)
            original = _typed(source) if _is_curve(source) else source
            sources.append(source)
            originals.append(original)
            reasons.append(self._arc_output(original))
        try:
            self._session.start_many(_json(sources), [r == 'native' for r in reasons], cancel)
        except ValueError:
            for event in events:
                self._start(event, cancel=cancel)
            return
        for reason in reasons:
            if reason is not None:
                self.arc_output[reason] += 1
        self._sources.extend(originals)

    def _arc_output(self, event):
        """How a lowered source arc/helix is written; None for other events.

        'native': one G2/G3 block (LoweringOptions(native_arcs=True), machine
        accepts the curve, exact words exist). Otherwise checked lines, with
        the reason: 'lines_policy' (native_arcs off), 'lines_machine' (plane,
        helix or sweep not accepted) or 'lines_precision' (no exactly
        consistent words at the configured decimals). The native session
        re-checks capabilities and certifies every decoded block regardless.
        """
        if not isinstance(event, Motion) or not isinstance(event.curve, Arc):
            return None
        if not getattr(self.lowering, 'native_arcs', False):
            return 'lines_policy'
        c = event.curve
        m = self.machine
        if (
            c.plane not in m.planes
            or abs(c.sweep_rad) > m.max_sweep_rad
            or not (m.helices if isinstance(c, Helix) else m.arcs)
        ):
            return 'lines_machine'
        post = deepcopy(self.post, _machine_memo(m))
        post.position_mm = self.decoder.position
        try:
            post.circular_values(c)
        except ValueError:
            return 'lines_precision'
        return 'native'

    def drain(self, max_segments=64, *, cancel=None):
        """Format/decode/check at most 64 planned segments, then atomically commit."""
        if self._session is None or self.finished:
            raise ValueError('generic drain lifecycle')
        preview = json.loads(self._session.preview(max_segments, cancel))
        events = [p['event'] for p in preview]
        ranges = [p['source_fraction_interval'] for p in preview]
        post, decoder, blocks, actual, effects, held = self._format(
            events, [self._sources[p['source']] for p in preview], ranges, cancel, renumber=True
        )
        out = self._checked_chunk(
            self._session.check_lowered(_json(ranges), _json(actual), _json(blocks), cancel, _held_blocks_json(held)),
            blocks,
            effects,
        )
        self.post = post
        self.decoder = decoder
        # Sources whose last segment was in this batch are complete.
        del self._sources[: sum(r[1] == 1.0 for r in ranges)]
        return out

    def _post_stretch(self, first, iterator, cancel):
        """Post one stretch of controller compensation by a whole amount:
        from ``first`` (compensation on) to the move after it turns off.

        The controller joins each written move with the next, so the stretch
        is written and read whole: the post writes each move's part side
        (``written_path``), the decoder reads the stretch and replays the
        controller's offset (``GCodeDecoder.end_stretch``), and each
        replayed move is checked against its planned one, in checked batches
        of at most 64 events. A stretch may be of any length."""
        events = [first]
        off = False
        while True:
            self._session.check_cancel(cancel)
            data = _event_data(events[-1])
            if off and data['kind'] == 'motion':
                break
            if data['kind'] == 'cutter_compensation' and data['side'] == 'off':
                off = True
            try:
                events.append(next(iterator))
            except StopIteration:
                raise ValueError('the events end inside a stretch of controller compensation') from None
        if self.machine.schedule_post_feeds:
            raise ValueError('feed scheduling is not posted together with controller compensation')
        source = [_event_data(e) for e in events]
        typed = [_typed(d) for d in source]
        if any(isinstance(t, (Cycle, Probe)) or isinstance(t, Motion) and t.kind in ('rapid', 'shift') for t in typed):
            raise ValueError('a stretch of controller compensation holds cutting moves only')
        motions = [t for t in typed if isinstance(t, Motion)]
        for t in motions:
            if isinstance(t.curve, Arc) and (
                self.lowering is not None
                and not getattr(self.lowering, 'native_arcs', False)
                or t.curve.plane not in self.machine.planes
                or abs(t.curve.sweep_rad) > self.machine.max_sweep_rad
                or not self.machine.arcs
            ):
                raise ValueError(
                    'an arc under controller compensation must be written as one G2/G3 block (the controller '
                    'offsets the written arc): post with lowering=LoweringOptions(native_arcs=True) on a machine '
                    'that takes it'
                )
        written = iter(written_path([t.curve for t in motions], typed[0].side, typed[0].amount_mm))
        post = deepcopy(self.post, _machine_memo(self.machine))
        decoder = self._clone_decoder()
        decoder.begin_stretch()
        blocks, read, held = [], [], []
        for data, original in zip(source, typed):
            self._session.check_cancel(cancel)
            kind = data['kind']
            event = replace(original, curve=next(written)) if kind == 'motion' else original
            post.position_mm = decoder.position
            post.source_event = original
            post.source_fraction = (0.0, 1.0) if kind == 'motion' else None
            name = 'on_' + ('motion' if kind == 'motion' else kind)
            placed = post._placed
            block = post._call(name, event)
            if post.machine is not self.machine:
                raise ValueError('hook changed the machine definition')
            decoded = decoder.read(block, _context(data))
            if decoder.ended or decoder.tool_pending:
                raise ValueError('event ended program or left a partial tool transition')
            post._hold_placed(name, placed, decoder.held)
            blocks.append(block)
            read.append(decoded)
            held.append(list(decoder.held))
        path = decoder.end_stretch()
        actual = [[path[e.index] if isinstance(e, StretchMove) else e for e in r] for r in read]
        for start in range(0, len(source), 64):
            self._session.check_cancel(cancel)
            end = min(start + 64, len(source))
            part = [[_typed(e.to_dict()) for e in a] for a in actual[start:end]]
            if self.lowering is None:
                raw = self._session.consume(
                    _json(source[start:end]),
                    _json([[e.to_dict() for e in a] for a in part]),
                    _json(blocks[start:end]),
                    cancel,
                    _held_blocks_json(held[start:end]),
                )
            else:
                arcs = [d['kind'] == 'motion' and d['motion']['curve']['kind'] == 'arc' for d in source[start:end]]
                self._session.start_many(_json(source[start:end]), arcs, cancel)
                self._sources.extend(typed[start:end])
                self.arc_output['native'] += sum(arcs)
                preview = json.loads(self._session.preview(end - start, cancel))
                if len(preview) != end - start or any(p['source_fraction_interval'] != [0.0, 1.0] for p in preview):
                    raise ValueError('a stretch of controller compensation must be posted one block per event')
                # Lowered runs number motions as they are decoded.
                for p, a in zip(preview, part):
                    if p['event']['kind'] == 'motion':
                        a[:] = [replace(e, id=p['event']['motion']['id']) if isinstance(e, Motion) else e for e in a]
                raw = self._session.check_lowered(
                    _json([p['source_fraction_interval'] for p in preview]),
                    _json([[e.to_dict() for e in a] for a in part]),
                    _json(blocks[start:end]),
                    cancel,
                    _held_blocks_json(held[start:end]),
                )
                del self._sources[: end - start]
            residual = getattr(decoder, 'compensation_residual_mm', 0)
            for check in json.loads(raw)['checked']:
                bound = check.get('deviation_bound_mm')
                if check.get('motion') is not None and (bound or 0) + residual > self.machine.tolerance_mm:
                    raise ValueError(
                        f'event {check["event_index"]}: the controller\'s compensated path is within '
                        f'{(bound or 0) + residual:.6f} mm of the plan (decoded {bound or 0:.6f} mm, start-up and '
                        f'near-tangent joins {residual:.6f} mm), beyond the output tolerance'
                    )
            yield self._checked_chunk(raw, blocks[start:end], tuple(e for a in part for e in a))
        self.post = post
        self.decoder = decoder

    def consume_events(self, events, *, cancel=None):
        """Yield bounded chunks in either mode, polling before pulling sources."""
        if self._session is None or self.finished or self.pending:
            raise ValueError('drain pending source before consuming events')
        queue = isinstance(events, (tuple, list)) or getattr(events, 'prefetch', False) is True
        # A source that says which events are in memory (ready()) queues
        # them, never waiting for more while some are queued.
        ready = getattr(events, 'ready', None)
        ready = ready if callable(ready) else None
        iterator = iter(events)
        held = None
        while True:
            self._session.check_cancel(cancel)
            if self.lowering is not None:
                # Sources that cannot block (a sequence) or that allow it
                # (prefetch) are queued so one checked batch covers up to 64
                # segments of several; any other iterator is pulled only once
                # the current source is drained. Feed scheduling and arcs
                # (their output form depends on the decoded start) take the
                # queue alone.
                limit = 64 if (queue or ready is not None) and not self.machine.schedule_post_feeds else 1
                done = False
                batch = []
                # A canned cycle and the events it covers (its hole's moves,
                # written as its one block) are checked in one batch: their
                # lines are the cycle's, so a batch of covered moves alone
                # would have no lines to prove them against.
                covered = 0
                while covered or len(self._sources) + len(batch) < limit:
                    queued = self._sources or batch
                    if held is None:
                        if not covered and queued and not queue and not ready():
                            break
                        self._session.check_cancel(cancel)
                        try:
                            held = next(iterator)
                        except StopIteration:
                            if covered:
                                raise ValueError(
                                    f'the events end inside a canned cycle ({covered} covered events missing)'
                                )
                            done = True
                            break
                    if not covered and _control_start(held):
                        if queued:
                            break  # the stretch is posted on its own
                        yield from self._post_stretch(held, iterator, cancel)
                        held = None
                        continue
                    covers = _cycle_covers(held)
                    if covers is not None:
                        if covered:
                            raise ValueError('a canned cycle starts inside another one')
                        if queued:
                            break  # the cycle starts a batch of its own
                        if covers + 1 > 64:
                            raise ValueError(
                                f'a canned cycle covering {covers} events cannot be checked in one batch '
                                '(at most 63): post this hole as explicit moves (canned_cycle=False)'
                            )
                        covered = covers
                        batch.append(held)
                        held = None
                        continue
                    # Only a native arc's output form depends on the decoded
                    # start (exact words there); lowered to lines it does not.
                    # A closed curve's lowered chain ends at its decoded
                    # start, known once the queued sources are output.
                    if (
                        not covered
                        and queued
                        and (getattr(self.lowering, 'native_arcs', False) and _is_curve(held) or _is_closed_curve(held))
                    ):
                        break
                    batch.append(held)
                    held = None
                    if covered:
                        covered -= 1
                group = bool(batch) and _cycle_covers(batch[0]) is not None
                if batch:
                    self._start_many(batch, cancel=cancel)
                if self.pending:
                    chunk = self.drain(cancel=cancel)
                    if group and self.pending:
                        # The cycle's covered moves lowered to more segments
                        # than one checked batch holds.
                        raise ValueError(
                            'a canned cycle and its covered moves did not fit one checked batch; '
                            'post this hole as explicit moves (canned_cycle=False)'
                        )
                    yield chunk
                if done:
                    while self.pending:
                        yield self.drain(cancel=cancel)
                    return
            else:
                # At most 64 events, never ending inside a canned cycle (its
                # covered moves have only the cycle's block as their lines).
                batch = []
                covered = 0
                while len(batch) < 64:
                    if held is None:
                        try:
                            held = next(iterator)
                        except StopIteration:
                            break
                    if not covered and _control_start(held):
                        if batch:
                            break  # the stretch is posted on its own
                        yield from self._post_stretch(held, iterator, cancel)
                        held = None
                        continue
                    covers = _cycle_covers(held)
                    if covers is not None:
                        if covered:
                            raise ValueError('a canned cycle starts inside another one')
                        if covers + 1 > 64:
                            raise ValueError(
                                f'a canned cycle covering {covers} events cannot be checked in one batch '
                                '(at most 63): post this hole as explicit moves (canned_cycle=False)'
                            )
                        if len(batch) + covers + 1 > 64:
                            break  # the cycle starts the next batch
                        covered = covers + 1
                    batch.append(held)
                    held = None
                    if covered:
                        covered -= 1
                if covered:
                    raise ValueError(f'the events end inside a canned cycle ({covered} covered events missing)')
                if not batch:
                    return
                yield self.consume(tuple(batch), cancel=cancel)

    def finish(self, *, cancel=None):
        if self._session is None or self.finished or self.pending:
            raise ValueError('generic finish lifecycle: drain pending source')
        self._session.check_cancel(cancel)
        post = deepcopy(self.post, _machine_memo(self.machine))
        decoder = self._clone_decoder()
        post.position_mm = decoder.position
        lines = post._call('on_finish')
        actions = decoder.read(lines)
        if not decoder.ended or any(
            not isinstance(a, (Spindle, Coolant))
            or isinstance(a, Spindle)
            and a.rpm != 0
            or isinstance(a, Coolant)
            and a.mode != 'off'
            for a in actions
        ):
            raise ValueError('finish needs stopped spindle/coolant and end; no extra motion/effects')
        out = self._checked_chunk(self._session.finish(_json(lines), cancel, _held_json(decoder.held)), [lines], ())
        self.post = post
        self.decoder = decoder
        self.finished = True
        return out


def stream_program(
    header,
    events,
    machine,
    *,
    post=GCodePost,
    decoder=NativeGCodeDecoder,
    cancel=None,
    run_id=None,
    lowering=None,
    setup_tolerance_mm=None,
):
    engine = PostEngine(machine, post, decoder=decoder, lowering=lowering, setup_tolerance_mm=setup_tolerance_mm)
    yield engine.begin(header, run_id=run_id, cancel=cancel)
    yield from engine.consume_events(events, cancel=cancel)
    yield engine.finish(cancel=cancel)


# Import after declarations so camlib.post and camlib.postprocessor can each be
# imported first (camlib.post re-exports the public authoring API).
from .post import Chunk, ToolSetting, _json, _event_data, _batch  # noqa: E402
