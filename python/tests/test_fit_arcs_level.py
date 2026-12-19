"""`fit_arcs` fits arcs on a level face of a CAD part, and costs no blocks where there is nothing to fit (#23).

`support/dome_floor.py`: a dome on a block. A circle projected on the block's flat top with `fit_arcs=True` was
posted as 284 lines, twice the 144 without the option: the chords are made finer to leave room for the arc, and no
arc was ever fitted. Three exact comparisons stood in the way, each failing by rounding on a real tessellation (the
top's vertices are a few 1e-15 mm apart in height): the run's heights had to be equal to the bit, a facet counted as
level only with three equal heights, and after the first line of a pass the fit was not tried again. The circle is
now three arcs.

On the dome itself a spiral is not an arc: there the option now merges the finer chords back where the merged
chord still holds the path error, so it costs few blocks (3% here, where it cost 7%).
"""

import math
import unittest
import warnings

try:
    import cadquery as cq
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.operations import Morph, Parallel, Project, RampEntry, Spiral, TraceArc, TracePath
from camlib.simulation import OperationUpdate, Simulation, StockSpec, Update

if cq is not None:
    from support import dome_floor as part

CUT = dict(feed_mm_min=1200, plunge_mm_min=400, spindle_rpm=12000, coolant="flood", tool_number=1, length_register=1)


def run(mesh, build):
    job = part.geodesic_job("boundary", mesh)
    op = build(job["tools"][0])
    moves, report = [], None
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        with Simulation(**dict(job, operations=(op,))) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    moves.append(update.motion)
                elif getattr(update, "stage", None) == "end":
                    report = update.report
            assert sim.state.finished
    return [m for m in moves if m["kind"] == "cut"], report


@unittest.skipIf(cq is None, "needs CadQuery")
class FitArcsLevelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh = part.surface()

    def test_the_top_is_level_only_to_rounding(self):
        # What the fix is for: the block's top does not come with one height to the bit.
        heights = {p[2] for t in self.mesh.triangles for p in t if abs(p[2] - part.BASE) < 1e-9}
        self.assertGreater(len(heights), 1)
        self.assertLess(max(heights) - min(heights), 1e-12)

    def test_a_projected_circle_on_the_flat_top_is_a_few_arcs(self):
        # A circle of radius 20 round the dome, on the block's top (the ball is clear of the dome from 17.9 mm).
        centre = (part.CX, part.CY)
        circle = TracePath((part.CX + 20.0, part.CY), (TraceArc(centre, 180.0), TraceArc(centre, 180.0)))
        entry = RampEntry(angle_deg=10, min_length_mm=1)

        def project(fit):
            return lambda tool: Project(
                "p", tool, self.mesh, part.BASE - 0.1, 40, (circle,), entry=entry, fit_arcs=fit, **CUT
            )

        chords, _ = run(self.mesh, project(False))
        arcs, report = run(self.mesh, project(True))
        self.assertGreater(len(chords), 100)
        self.assertLessEqual(len(arcs), 4)
        self.assertEqual(report["fitted_arcs"], len(arcs))
        # The same circle, against the part: each arc about the circle's centre at its radius, the ball resting on
        # the top (its tip the safety margin and the mesh's error above it at most), all the way round.
        swept = 0.0
        for move in arcs:
            curve = move["curve"]
            self.assertEqual(curve["kind"], "arc")
            self.assertLess(math.dist(curve["center"][:2], centre), 0.005)
            for end in (curve["start"], curve["end"]):
                self.assertAlmostEqual(math.dist(end[:2], centre), 20.0, delta=0.005)
                self.assertGreaterEqual(end[2], part.BASE)
                self.assertLess(end[2], part.BASE + 0.02)
            swept += abs(curve["sweep_rad"])
        self.assertAlmostEqual(swept, 2 * math.pi, delta=0.01)

    def test_on_the_dome_the_option_costs_no_blocks(self):
        def spiral(fit):
            return lambda tool: Spiral(
                "s", tool, self.mesh, part.BASE - 0.1, 0.6, 40, (part.CX, part.CY), outer_radius_mm=14.0,
                entry=RampEntry(angle_deg=10, min_length_mm=1), fit_arcs=fit, **CUT,
            )  # fmt: skip

        plain, _ = run(self.mesh, spiral(False))
        fitted, report = run(self.mesh, spiral(True))
        # Before: 7% more blocks with the option on a dome. Now 3% here (4,587 against 4,448: a merged chord must
        # still hold the path error over the dome's curve, so not every pair merges) and 5% fewer on a larger part
        # whose spiral runs out onto its flat floor.
        self.assertLessEqual(len(fitted), 1.05 * len(plain))
        # And the ball is on the dome all the same: every position's centre a ball radius off the sphere, within
        # the mesh's error, the safety margin and the path error.
        for move in fitted:
            for p in (move["curve"]["start"], move["curve"]["end"]):
                off = math.dist((p[0], p[1], p[2] + part.BALL), (part.CX, part.CY, part.SZ)) - part.SPHERE - part.BALL
                self.assertGreaterEqual(off, -part.MAX_ERROR - 1e-6)
                self.assertLess(off, part.MAX_ERROR + 0.005 + 0.005 + 1e-3)

    def test_a_spiral_beside_the_part_is_arcs_too(self):
        """A spiral over the whole part runs out past the block, the ball on the machining base there (0.1 mm under
        the block's top). No arc was fitted there: the proof asked for a face under each chord, and beside the part
        there is none, only the base, which the ball cannot go below (#40)."""

        def spiral(fit):
            return lambda tool: Spiral(
                "s", tool, self.mesh, part.BASE - 0.1, 0.5, 40, (part.CX, part.CY),
                entry=RampEntry(angle_deg=10, min_length_mm=1), fit_arcs=fit, **CUT,
            )  # fmt: skip

        def beside(move):
            end = move["curve"]["end"]
            return end[0] < 0 or end[0] > part.LENGTH or end[1] < 0 or end[1] > part.WIDTH

        def length(move):
            curve = move["curve"]
            if curve["kind"] == "line":
                return math.dist(curve["start"], curve["end"])
            return abs(curve["sweep_rad"]) * math.dist(curve["start"][:2], curve["center"][:2])

        plain, _ = run(self.mesh, spiral(False))
        fitted, report = run(self.mesh, spiral(True))
        arcs = [m for m in fitted if beside(m) and m["curve"]["kind"] == "arc"]
        lines = [m for m in fitted if beside(m) and m["curve"]["kind"] == "line"]
        # 209 arcs where there were none, carrying two thirds of the cutting beside the block (the rest is where
        # the ball rolls over the block's edge, which is not level).
        self.assertGreater(len(arcs), 150)
        self.assertGreater(sum(map(length, arcs)), 0.6 * sum(map(length, arcs + lines)))
        self.assertLess(len(lines), 0.7 * sum(1 for m in plain if beside(m)))
        # On the part's own floor nearly all of it is arcs, as before.
        self.assertLess(len(fitted), 0.75 * len(plain))
        # An arc beside the block is at the base: the ball's tip on the floor plane, to the planning margin (or on
        # the block's top, for one that only ends on the block's edge).
        on_base = [m for m in arcs if abs(m["curve"]["end"][2] - (part.BASE - 0.1)) < 0.02]
        self.assertGreater(len(on_base), 0.9 * len(arcs))
        for move in arcs:
            self.assertEqual(move["curve"]["start"][2], move["curve"]["end"][2])
            self.assertLess(abs(move["curve"]["end"][2] - part.BASE + 0.05), 0.08)
        # And the ball is nowhere in the part along them (the middle of each arc too).
        for move in arcs:
            curve = move["curve"]
            cx, cy = curve["center"][:2]
            radius = math.dist(curve["start"][:2], (cx, cy))
            a0 = math.atan2(curve["start"][1] - cy, curve["start"][0] - cx)
            for t in (0.0, 0.25, 0.5, 0.75, 1.0):
                a = a0 + t * curve["sweep_rad"]
                centre = (cx + radius * math.cos(a), cy + radius * math.sin(a), curve["start"][2] + part.BALL)
                self.assertGreaterEqual(part.part_distance(centre), part.BALL - part.MAX_ERROR - 1e-6)

    def test_turns_that_climb_are_helices_when_asked(self):
        """On the dome a turn of the spiral climbs, so no level arc fits it. Its height is linear in the angle to
        well within the band, and with `fit_helices` it is cut as a helix (#40). The mesh has to be as smooth as
        the band for that: the ball's path follows the facets, and on the part's usual mesh (0.01 mm) it wanders
        more than the 0.0025 mm an arc may be off its run, so this is on one meshed to 0.002 mm."""
        from camlib.cadquery import export_surface_mesh

        fine = export_surface_mesh(
            part.target(), source=dict(model="dome on a floor", revision="1"), max_error_mm=0.002
        )

        def spiral(**fit):
            return lambda tool: Spiral(
                "s", tool, fine, part.BASE - 0.1, 0.5, 40, (part.CX, part.CY), outer_radius_mm=17.0,
                entry=RampEntry(angle_deg=10, min_length_mm=1), **fit, **CUT,
            )  # fmt: skip

        plain, _ = run(fine, spiral())
        arcs_only, _ = run(fine, spiral(fit_arcs=True))
        fitted, report = run(fine, spiral(fit_arcs=True, fit_helices=True))
        # Without the option nothing is a helix, and the dome stays lines.
        self.assertEqual({m["curve"]["kind"] for m in arcs_only}, {"line", "arc"})
        self.assertGreater(len(arcs_only), 0.9 * len(plain))
        # With it: a twentieth of the blocks.
        helices = [m for m in fitted if m["curve"]["kind"] == "helix"]
        self.assertGreater(len(helices), 150)
        self.assertEqual(report["fitted_helices"], len(helices))
        self.assertLess(len(fitted), 0.1 * len(plain))
        # Along every helix (its ends and seven points between, the height linear in the angle as a controller
        # cuts it) the ball is a ball radius off the sphere, within the mesh's error below and the planning margin
        # and the path error above.
        for move in helices:
            curve = move["curve"]
            cx, cy = curve["center"][:2]
            radius = math.dist(curve["start"][:2], (cx, cy))
            a0 = math.atan2(curve["start"][1] - cy, curve["start"][0] - cx)
            self.assertNotEqual(curve["start"][2], curve["end"][2])
            self.assertAlmostEqual(math.dist(curve["end"][:2], (cx, cy)), radius, delta=0.003)
            for k in range(9):
                t = k / 8
                a = a0 + t * curve["sweep_rad"]
                z = curve["start"][2] + t * (curve["end"][2] - curve["start"][2])
                centre = (cx + radius * math.cos(a), cy + radius * math.sin(a), z + part.BALL)
                if math.hypot(centre[0] - part.CX, centre[1] - part.CY) > 16.5:
                    continue  # at the dome's foot the ball is on the floor as well
                off = math.dist(centre, (part.CX, part.CY, part.SZ)) - part.SPHERE - part.BALL
                self.assertGreaterEqual(off, -0.002 - 1e-6, move)
                self.assertLess(off, 0.002 + 0.005 + 0.005 + 1e-3, move)
        # Helices need arcs.
        with self.assertRaisesRegex(Exception, "fit_helices needs fit_arcs"):
            run(fine, spiral(fit_helices=True))

    def test_fitted_helices_post_as_one_block_each(self):
        """Through the post that decodes every block and certifies it against its source move: each helix is one
        G2/G3 block with a Z word."""
        import dataclasses

        from camlib.cadquery import export_surface_mesh
        from camlib.motion import Program
        from camlib.post import LoweringOptions, ToolSetting, post_program
        from camlib.postprocessor import _typed
        from camlib.simulation import OperationUpdate
        from camlib.tools import ToolAssembly
        from test_arc_output_policy import adaptive_job

        fine = export_surface_mesh(
            part.target(), source=dict(model="dome on a floor", revision="1"), max_error_mm=0.002
        )
        job = part.geodesic_job("boundary", fine)
        op = Spiral(
            "s", job["tools"][0], fine, part.BASE - 0.1, 0.5, 40, (part.CX, part.CY), outer_radius_mm=17.0,
            entry=RampEntry(angle_deg=10, min_length_mm=1), fit_arcs=True, fit_helices=True, **CUT,
        )  # fmt: skip
        events, helices = [], 0
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            with Simulation(**dict(job, operations=(op,))) as sim:
                manifest = sim.state.manifest
                for update in sim.run_operations():
                    if isinstance(update, OperationUpdate):
                        events.extend(_typed(e) for e in update.events)
                    elif isinstance(update, Update):
                        events.append(_typed(dict(kind="motion", motion=update.motion)))
                        helices += update.motion["curve"]["kind"] == "helix"
        tools = tuple(ToolAssembly.from_dict(t) for t in manifest["tools"])
        program = Program("helices", "1", tools, tuple(manifest["initial_position_mm"]), tuple(events))
        _, machine = adaptive_job(0.6)
        machine = dataclasses.replace(
            machine,
            tools=(
                ToolSetting.for_tool(
                    tools[0], number=1, length_register=1, position_after_mm=tuple(manifest["initial_position_mm"])
                ),
            ),
        )
        text = "".join(c.text for c in post_program(program, machine, lowering=LoweringOptions(native_arcs=True)))
        lines = text.splitlines()
        climbing = [line for line in lines if line.startswith(("G2 ", "G3 ")) and " Z" in line]
        self.assertGreater(helices, 150)
        self.assertEqual(len(climbing), helices)
        # The whole operation: under 600 blocks where its lines alone were 8,600.
        self.assertLess(len(lines), 600)

    def test_unfitted_chord_fallback_adds_no_moves_on_sloped_and_flat_surfaces(self) -> None:
        """#23: keeping unfitted chords alongside fine chords means fit_arcs=True
        never adds cut moves on passes where no arc or helix pays for the finer
        chords (Spiral/Project on a ramp, Parallel on a flat plate), while
        preserving arc fitting on level curved paths (Morph)."""
        from camlib.tools import BallEndMill, HolderSection, ToolAssembly

        def run_op(stock_cfg: dict, op: object) -> tuple[list[dict], dict]:
            cuts: list[dict] = []
            report: dict = {}
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                with Simulation(**dict(stock_cfg, operations=(op,))) as sim:
                    for update in sim.run_operations():
                        if isinstance(update, Update) and update.motion["kind"] == "cut":
                            cuts.append(update.motion)
                        elif isinstance(update, OperationUpdate) and update.report is not None:
                            report = update.report
            return cuts, report

        tool = ToolAssembly(
            "ball4",
            BallEndMill("b4", diameter=4, flute_length=16, overall_length=60),
            30,
            70,
            (HolderSection(30, 70, 4, 4),),
        )
        entry = RampEntry(angle_deg=10, min_length_mm=1)

        # Sloped ramp: Z rises linearly from 2 mm at X=0 to 10 mm at X=40.
        ramp_mesh = {
            "version": 1,
            "units": "mm",
            "triangles": [
                [[0.0, 0.0, 2.0], [40.0, 0.0, 10.0], [40.0, 40.0, 10.0]],
                [[0.0, 0.0, 2.0], [40.0, 40.0, 10.0], [0.0, 40.0, 2.0]],
            ],
            "surface_error_mm": 0.0,
            "source": {"model": "ramp", "revision": "1"},
        }
        ramp_cfg = dict(
            stock=StockSpec(min_mm=(0.0, 0.0, 0.0), max_mm=(40.0, 40.0, 12.0)),
            tools=(tool,),
            revision="1",
            initial_position_mm=(0.0, 0.0, 20.0),
        )
        sp_off = Spiral(
            "s", tool, ramp_mesh, 0, 1.5, 20, (20.0, 20.0), outer_radius_mm=14.0, entry=entry, fit_arcs=False, **CUT
        )
        sp_on = Spiral(
            "s", tool, ramp_mesh, 0, 1.5, 20, (20.0, 20.0), outer_radius_mm=14.0, entry=entry, fit_arcs=True, **CUT
        )
        sp_hel = Spiral(
            "s",
            tool,
            ramp_mesh,
            0,
            1.5,
            20,
            (20.0, 20.0),
            outer_radius_mm=14.0,
            entry=entry,
            fit_arcs=True,
            fit_helices=True,
            **CUT,
        )
        sp_off_cuts, _ = run_op(ramp_cfg, sp_off)
        sp_on_cuts, _ = run_op(ramp_cfg, sp_on)
        sp_hel_cuts, _ = run_op(ramp_cfg, sp_hel)
        self.assertLessEqual(len(sp_on_cuts), len(sp_off_cuts))
        self.assertLessEqual(len(sp_hel_cuts), len(sp_off_cuts))

        circle = TracePath((30.0, 20.0), (TraceArc((20.0, 20.0), 180.0), TraceArc((20.0, 20.0), 180.0)))
        pr_off = Project("p", tool, ramp_mesh, 0, 20, (circle,), entry=entry, fit_arcs=False, **CUT)
        pr_on = Project("p", tool, ramp_mesh, 0, 20, (circle,), entry=entry, fit_arcs=True, **CUT)
        pr_off_cuts, _ = run_op(ramp_cfg, pr_off)
        pr_on_cuts, _ = run_op(ramp_cfg, pr_on)
        self.assertLessEqual(len(pr_on_cuts), len(pr_off_cuts))

        # Flat plate: Parallel adds no extra moves; Morph still fits arcs cleanly.
        plate_mesh = {
            "version": 1,
            "units": "mm",
            "triangles": [
                [[0.0, 0.0, 5.0], [100.0, 0.0, 5.0], [100.0, 20.0, 5.0]],
                [[0.0, 0.0, 5.0], [100.0, 20.0, 5.0], [0.0, 20.0, 5.0]],
            ],
            "surface_error_mm": 0.0,
            "source": {"model": "plate", "revision": "1"},
        }
        plate_cfg = dict(
            stock=StockSpec(min_mm=(0.0, 0.0, 0.0), max_mm=(100.0, 20.0, 10.0)),
            tools=(tool,),
            revision="1",
            initial_position_mm=(0.0, 0.0, 20.0),
        )
        pa_off = Parallel("pa", tool, plate_mesh, 0, 2.0, 20, entry=entry, link_within_mm=0.0, fit_arcs=False, **CUT)
        pa_on = Parallel("pa", tool, plate_mesh, 0, 2.0, 20, entry=entry, link_within_mm=0.0, fit_arcs=True, **CUT)
        pa_off_cuts, _ = run_op(plate_cfg, pa_off)
        pa_on_cuts, _ = run_op(plate_cfg, pa_on)
        self.assertLessEqual(len(pa_on_cuts), len(pa_off_cuts))

        a0 = math.radians(110)
        from_arc = TracePath((50 + 33 * math.cos(a0), -30 + 33 * math.sin(a0)), (TraceArc((50, -30), -40.0),))
        to_arc = TracePath((50 + 38 * math.cos(a0), -30 + 38 * math.sin(a0)), (TraceArc((50, -30), -40.0),))
        mo_off = Morph("m", tool, plate_mesh, 0, 1.0, 20, from_arc, to_arc, entry=entry, fit_arcs=False, **CUT)
        mo_on = Morph("m", tool, plate_mesh, 0, 1.0, 20, from_arc, to_arc, entry=entry, fit_arcs=True, **CUT)
        mo_off_cuts, _ = run_op(plate_cfg, mo_off)
        mo_on_cuts, mo_rep = run_op(plate_cfg, mo_on)
        self.assertGreaterEqual(mo_rep.get("fitted_arcs", 0), 5)
        self.assertLess(len(mo_on_cuts), 0.1 * len(mo_off_cuts))


if __name__ == "__main__":
    unittest.main()
