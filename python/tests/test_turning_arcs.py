"""Turning: a profile's arcs are posted as native G2/G3 (G18), not as chords.

The posted arcs are checked against the part's drawing with this file's own
geometry (nothing of the planner's): every point of a posted arc, moved from
the imaginary tip to the nose center, is one nose radius from the profile.
"""

import math
import unittest

from camlib.post import GCodeDialect, LoweringOptions

from test_turning import job, lathe

RN = 0.8
BULGE = math.tan(math.pi / 8)  # a quarter turn
# A ball end (radius 6), a concave fillet (radius 3) into a shoulder and a
# sharp outer corner: (radius, z, bulge).
ROUNDED = ((0, 0, BULGE), (6, -6, 0), (6, -20, -BULGE), (9, -23, 0), (14, -23, 0), (14, -40, 0))


def distance(z, r):
    """From (z, r) to the ROUNDED profile, from its drawing."""

    def segment(a, b):
        d = (b[0] - a[0], b[1] - a[1])
        t = max(0.0, min(1.0, ((z - a[0]) * d[0] + (r - a[1]) * d[1]) / (d[0] ** 2 + d[1] ** 2)))
        return math.hypot(z - a[0] - t * d[0], r - a[1] - t * d[1])

    def quarter(c, radius, a0):
        # A quarter circle from angle a0 (from +z toward +r); its ends
        # belong to the neighbouring lines as well.
        a = math.atan2(r - c[1], z - c[0])
        if (a - a0) % math.tau <= math.pi / 2:
            return abs(math.hypot(z - c[0], r - c[1]) - radius)
        return math.inf

    return min(
        math.hypot(z, r),
        quarter((-6, 0), 6, 0),
        segment((-6, 6), (-20, 6)),
        quarter((-20, 9), 3, math.pi),
        segment((-23, 9), (-23, 14)),
        segment((-23, 14), (-40, 14)),
    )


def blocks(nc, *, diameter=False):
    """The motion blocks of a lathe program, read with a plain modal reader:
    (code, start, end, centre) in (x radius, z); centre None for a line."""
    x = z = None
    code = None
    out = []
    for line in nc:
        words = line.split()
        if not words or words[0].startswith("("):
            continue
        values = {}
        for w in words:
            if w in ("G0", "G1", "G2", "G3"):
                code = w
            elif w[0] in "XZIK" and w[1:].replace(".", "").replace("-", "").isdigit():
                values[w[0]] = float(w[1:])
        if not values.keys() & set("XZ"):
            continue
        end = (values.get("X", 0) / (2 if diameter else 1) if "X" in values else x, values.get("Z", z))
        centre = None
        if code in ("G2", "G3"):
            # I and K are incremental from the start, I a radius value.
            centre = (x + values.get("I", 0), z + values.get("K", 0))
        out.append((code, (x, z), end, centre))
        x, z = end
    return out


def arc_points(code, start, end, centre, n=100):
    """Points (x, z) along a G18 arc: G3 turns from +Z toward +X (counter-
    clockwise seen from +Y), G2 the other way."""
    radius = math.hypot(start[0] - centre[0], start[1] - centre[1])
    a0 = math.atan2(start[0] - centre[0], start[1] - centre[1])
    a1 = math.atan2(end[0] - centre[0], end[1] - centre[1])
    sweep = (a1 - a0) % math.tau if code == "G3" else -((a0 - a1) % math.tau)
    return [
        (centre[0] + radius * math.sin(a0 + sweep * k / n), centre[1] + radius * math.cos(a0 + sweep * k / n))
        for k in range(n + 1)
    ]


class TurningArcsTest(unittest.TestCase):
    def setUp(self):
        self.plan = job(profile=ROUNDED).plan()
        self.machine = lathe(self.plan)

    def post(self, machine=None, **options):
        return self.plan.job.post_nc("lathe", machine=machine or self.machine, accept={"unchecked_machine"}, **options)

    def test_finish_posts_the_ball_fillet_and_corner_as_arcs(self):
        posted = self.post()
        nc = posted.text.splitlines()
        arcs = [b for b in blocks(nc) if b[3] is not None]
        # The ball end (G3), the fillet (G2) and the nose rolling round the
        # sharp corner at r 14 (G3), each one block.
        self.assertEqual([b[0] for b in arcs], ["G3", "G2", "G3"], nc)
        radii = [math.hypot(b[1][0] - b[3][0], b[1][1] - b[3][1]) for b in arcs]
        for got, want in zip(radii, (6 + RN, 3 - RN, RN)):
            self.assertAlmostEqual(got, want, delta=2e-3)
        # Every posted arc, at the nose center (the imaginary tip is one nose
        # radius toward the axis and toward -z of it), is one nose radius
        # from the drawn profile: within the 3-decimal words.
        for code, start, end, centre in arcs:
            for x, z in arc_points(code, start, end, centre):
                self.assertAlmostEqual(distance(z + RN, x + RN), RN, delta=2e-3, msg=(code, start, end, centre))
        # The material and part checks pass on the posted program.
        self.assertEqual(posted.material["gouge"]["assessment"], "within_tolerance")
        self.assertEqual(posted.material["residual"]["definite_cells"], 0, posted.material["findings"][:3])

    def test_the_plane_is_selected_once_for_all_arcs(self):
        """#204: G18 is modal (modal group 2), so the header's G18 is the only
        one in a lathe program; the decoder reads every arc in XZ from it."""
        from camlib.motion import Arc, Motion
        from camlib.post import NativeGCodeDecoder

        nc = self.post().text.splitlines()
        self.assertEqual(sum(line.split()[0] in ("G2", "G3") for line in nc if line), 3)
        self.assertEqual([line for line in nc if line in ("G17", "G18", "G19")], ["G18"], nc)

        def planes(lines):
            decoder = NativeGCodeDecoder(self.machine, self.plan.program)
            events = [e for x in lines for e in decoder.read_line(x, dict(id=1, operation="file", kind="cut"))]
            return [e.curve.plane for e in events if isinstance(e, Motion) and isinstance(e.curve, Arc)]

        self.assertEqual(planes(nc), ["xz"] * 3)
        # Without that one G18 no arc has a plane: the program is refused.
        with self.assertRaises(ValueError):
            planes([line for line in nc if line != "G18"])

    def test_arcs_take_far_fewer_blocks_than_their_chords(self):
        native = self.post().text.splitlines()
        # The same plan with every curve as checked line segments (chords
        # of a convex arc pass inside it, toward the part: they must stay
        # within the setup's tolerance, 0.001 here, or the replay refuses).
        chords = self.post(lowering=LoweringOptions(chord_tolerance_mm=2e-4)).text.splitlines()
        self.assertFalse([b for b in blocks(chords) if b[3] is not None])
        self.assertLess(len(native) + 30, len(chords), (len(native), len(chords)))

    def test_diameter_mode_keeps_arc_centres_as_radius_values(self):
        machine = lathe(self.plan, GCodeDialect(x_diameter=True))
        nc = self.post(machine).text.splitlines()
        arcs = [line for line in nc if line.split()[0] in ("G2", "G3")]
        self.assertEqual(len(arcs), 3, nc)
        # The fillet: from the tip on the r 6 diameter round to r 8.2 at
        # the shoulder (X a diameter), its centre 2.2 above the start (I a
        # radius value, as FANUC and Centroid lathes read it).
        fillet = arcs[1].split()
        self.assertEqual(fillet[0], "G2")
        self.assertIn("X16.4", fillet)
        self.assertIn("I2.2", fillet)
        # Read back with X halved, the arcs are the radius-mode ones.
        radius_mode = [b for b in blocks(self.post().text.splitlines()) if b[3] is not None]
        diameter_mode = [b for b in blocks(nc, diameter=True) if b[3] is not None]
        self.assertEqual(len(diameter_mode), 3)
        for a, b in zip(radius_mode, diameter_mode):
            self.assertEqual(a[0], b[0])
            for p, q in zip(a[1:], b[1:]):
                self.assertAlmostEqual(p[0], q[0], delta=1e-9)
                self.assertAlmostEqual(p[1], q[1], delta=1e-9)

    def test_fanuc_and_centroid_lathe_posts_write_the_arcs(self):
        from camlib.post import ToolSetting
        from test_drill_cycles import example

        tools = tuple(
            ToolSetting.for_tool(
                t, number=i, length_register=i, position_after_mm=self.plan.program.initial_position_mm
            )
            for i, t in enumerate(self.plan.program.tools, 1)
        )
        declared = dict(
            output_units="mm",
            decimals=3,
            max_feed_mm_min=5000,
            arcs=True,
            helices=False,
            max_sweep_rad=math.tau,
            max_tool_number=12,
            max_length_register=12,
            tool_changes=True,
            flood=True,
            mist=False,
            rapid_mm_min=8000,
            max_spindle_rpm=4000,
        )
        for name, point in (("fanuc_lathe_post", "."), ("centroid_lathe_post", "")):
            module = example(name)
            fanuc = "fanuc" in name
            machine = module.define_machine("Lathe", tools, **declared, **(dict(program_number=1001) if fanuc else {}))
            with self.subTest(post=name):
                # Both posts demand exactly consistent arc words
                # (radius_tolerance_mm=0) and their own decoders read the
                # program back: no lowering is needed for these arcs.
                nc = self.post(
                    machine,
                    post=module.FanucLathePost if fanuc else module.CentroidLathePost,
                    decoder=module.FanucLatheDecoder if fanuc else module.CentroidLatheDecoder,
                ).text.splitlines()
                arcs = [line.split() for line in nc if line.split()[0] in ("G2", "G3")]
                # X a diameter, I and K radius values from the start.
                self.assertEqual(
                    [a[:5] for a in arcs],
                    [
                        ["G3", f"X12{point}", "Z-6.8", "K-6.8", f"I0{point}"],
                        ["G2", "X16.4", f"Z-23{point}", f"K0{point}", "I2.2"],
                        ["G3", f"X28{point}", "Z-23.8", "K-0.8", f"I0{point}"],
                    ],
                )
                for code, start, end, centre in blocks(nc, diameter=True):
                    if centre is None:
                        continue
                    for x, z in arc_points(code, start, end, centre):
                        self.assertAlmostEqual(distance(z + RN, x + RN), RN, delta=2e-3)

    def test_posted_arcs_replay_on_the_stock(self):
        from camlib.playback import Cursor, Player

        with self.plan.job.post("lathe", machine=self.machine) as run:
            run.wait()
            player = Player(run)
            player.seek(Cursor(run.status()["available"]))
            posted = player.state.stock()
        # The decoded program (3-decimal arcs) removes the planned stock to
        # within its output rounding.
        worst = max(
            abs(a["outer"]["upper_mm"] - b["outer"]["upper_mm"])
            for a, b in zip(posted["cells"], self.plan.stock["cells"])
        )
        self.assertLess(worst, 2e-3)

    def test_an_arc_plays_back_part_way(self):
        from camlib.playback import Cursor, Player

        with self.plan.job.record("lathe", rapid_mm_min=6000) as run:
            run.wait()
            player = Player(run)
            total = run.status()["available"]
            # Half way along each finishing arc: the stock there lies
            # between the stock before and after the whole move (strictly
            # on the ball end; the first half of the roll round the corner
            # only passes where the shoulder's pass already cut).
            arcs = strict = 0
            for k in range(total):
                player.seek(Cursor(k, 0.5))
                motion = player.motion
                if motion["curve"]["kind"] != "arc":
                    continue
                self.assertEqual((motion["operation"], motion["curve"]["plane"]), ("finish", "xz"))
                half = player.state.volume()["removed_lower_mm3"]
                player.seek(Cursor(k))
                before = player.state.volume()["removed_lower_mm3"]
                player.seek(Cursor(k + 1))
                after = player.state.volume()["removed_lower_mm3"]
                self.assertTrue(before <= half <= after and before < after, (k, before, half, after))
                strict += before < half < after
                player.seek(Cursor(k, 1.0))
                self.assertAlmostEqual(player.state.volume()["removed_lower_mm3"], after, places=6)
                arcs += 1
            self.assertEqual(arcs, 3)
            self.assertGreaterEqual(strict, 1)


# Exact SHA-256 of ROUNDED posted on main (507a56f) with setup tolerance 0.001
# and machine tolerance 0.001 (machine tolerance no looser than setup's).
ROUNDED_EQUAL_TOLERANCE_SHA256 = {
    "fanuc_lathe_post": "6ba04fd4a5019abf4b15d48334ad4541a53e12b6b5ac3593c6b393a22e47a8ae",
    "centroid_lathe_post": "71c109e173ebba1cd0d7f7eb62e36eade4f38c068aa2c3a257c60ba953be86c7",
}


class TurningSetupTolerancePostingTest(unittest.TestCase):
    """#464: turning posting bounds arc words and chord lowering to
    min(machine.tolerance_mm, setup.tolerance_mm) and refuses or lowers an arc
    at posting instead of failing late at read-back."""

    @staticmethod
    def grooved_barrel(*, tolerance_mm=0.001):
        """Cone r 14 -> r 11 over z 0 -> -75, an R1 groove at z -35; faced,
        roughed and finished with an 80-degree insert in a 95-degree holder,
        0.4 mm nose."""
        import camlib

        r34 = 14 - 3 * (34 / 75)
        r36 = 14 - 3 * (36 / 75)
        profile = ((0, 0, 0), (14, 0, 0), (r34, -34, -1.0), (r36, -36, 0), (11, -75, 0))
        insert = camlib.TurningInsert.iso_code("CNMG120404", approach_angle_deg=95)
        holder = camlib.TurningHolder.rectangle(
            insert=insert,
            nose_radius_mm=0.4,
            side="outer",
            width_mm=20,
            length_mm=125,
            offset_mm=0,
            y_mm=(-20, 3),
        )
        cutter = camlib.TurningTool(
            "t", insert=insert, side="outer", hand="right", holder=holder, seat=camlib.TurningSeat(0, 0)
        )
        stock = camlib.TurnStockSpec(-80, 2, 16)
        return job(
            stock=stock,
            profile=profile,
            chuck_z_mm=-80,
            tolerance_mm=tolerance_mm,
            tools=(camlib.TurnToolSetting(cutter, 1, 1),),
            operations=(
                camlib.TurnFace("face", "t", 0, stepdown_mm=1, feed_mm_rev=0.15, rpm=1200),
                camlib.TurnRough("rough", "t", depth_of_cut_mm=1.5, allowance_mm=0.3, feed_mm_rev=0.2, rpm=1200),
                camlib.TurnFinish("finish", "t", feed_mm_rev=0.1, rpm=1500),
            ),
            initial_position_mm=(40, 30),
        ).plan()

    @staticmethod
    def lathe_post(plan, name, *, output_units="mm", decimals=3, tolerance_mm=None):
        from camlib.post import ToolSetting
        from test_drill_cycles import example

        module = example(name)
        fanuc = "fanuc" in name
        tools = tuple(
            ToolSetting.for_tool(t, number=i, length_register=i, position_after_mm=plan.program.initial_position_mm)
            for i, t in enumerate(plan.program.tools, 1)
        )
        extra = dict(program_number=1001) if fanuc else {}
        if tolerance_mm is not None:
            extra["tolerance_mm"] = tolerance_mm
        machine = module.define_machine(
            "Lathe",
            tools,
            output_units=output_units,
            decimals=decimals,
            max_feed_mm_min=5000,
            arcs=True,
            helices=False,
            max_sweep_rad=math.tau,
            max_tool_number=12,
            max_length_register=12,
            tool_changes=True,
            flood=True,
            mist=False,
            rapid_mm_min=8000,
            max_spindle_rpm=4000,
            **extra,
        )
        post = module.FanucLathePost if fanuc else module.CentroidLathePost
        decoder = module.FanucLatheDecoder if fanuc else module.CentroidLatheDecoder
        return machine, post, decoder

    def test_grooved_barrel_front_corner_refused_at_posting_without_lowering(self):
        # Default machine tolerance_mm (0.01) is looser than setup 0.001 mm.
        # Without lowering, the front-corner arc (13.6, 0, 0) -> (14.0, 0, -0.416)
        # has no consistent words within 0.001 mm and is refused at posting by
        # name (not later at read-back).
        plan = self.grooved_barrel(tolerance_mm=0.001)
        for name in ("fanuc_lathe_post", "centroid_lathe_post"):
            machine, post, decoder = self.lathe_post(plan, name)
            self.assertEqual(machine.tolerance_mm, 0.01)
            with self.subTest(post=name):
                with self.assertRaises(Exception) as refused:
                    plan.job.post_nc("lathe", machine=machine, post=post, decoder=decoder, accept={"unchecked_machine"})
                message = str(refused.exception)
                self.assertIn("Arc (13.6, 0.0, 0.0)", message)
                self.assertIn("setup's tolerance_mm (0.001 mm)", message)
                self.assertIn("LoweringOptions(native_arcs=True)", message)
                self.assertIn("Machine(decimals=4)", message)
                self.assertIn("larger setup tolerance_mm", message)
                self.assertNotIn("in the program as it was read back", message)

    def test_grooved_barrel_posts_and_reads_back_clean_with_native_arcs_lowering(self):
        # Both FANUC and Centroid (comment 1) at 3 decimals mm with default
        # machine tolerance_mm (0.01) and LoweringOptions(native_arcs=True):
        # chord_tolerance_mm (default 0.0025) is capped to min(0.01, 0.001)/2
        # = 0.0005, the front-corner arc lowers to checked chords, and the
        # read-back passes clean.
        plan = self.grooved_barrel(tolerance_mm=0.001)
        for name in ("fanuc_lathe_post", "centroid_lathe_post"):
            machine, post, decoder = self.lathe_post(plan, name)
            self.assertEqual(machine.tolerance_mm, 0.01)
            with self.subTest(post=name):
                with plan.job.post(
                    "lathe",
                    machine=machine,
                    post=post,
                    decoder=decoder,
                    lowering=LoweringOptions(native_arcs=True),
                ) as run:
                    report = run.export(accept={"unchecked_machine"})
                    manifest = run.posting_manifest()
                    status = run.posting_status()
                self.assertEqual(manifest["lowering_policy"]["chord_tolerance_mm"], 0.0005)
                self.assertGreaterEqual(status["arc_output"]["lines_precision"], 1)
                self.assertEqual(report["material"]["gouge"]["assessment"], "within_tolerance")
                self.assertEqual(report["findings"], ())
                self.assertTrue(report["text"])

        # Inch at 4 decimals: setup 0.0015, machine 0.0022 (chord capped to
        # 0.00075 when caller asks for 0.001, kept at 0.0005 when tighter).
        inch_plan = self.grooved_barrel(tolerance_mm=0.0015)
        for name in ("fanuc_lathe_post", "centroid_lathe_post"):
            machine, post, decoder = self.lathe_post(
                inch_plan, name, output_units="inch", decimals=4, tolerance_mm=0.0022
            )
            for asked, expected in ((0.001, 0.00075), (0.0005, 0.0005)):
                with self.subTest(post=name, chord_tolerance_mm=asked):
                    with inch_plan.job.post(
                        "lathe",
                        machine=machine,
                        post=post,
                        decoder=decoder,
                        lowering=LoweringOptions(native_arcs=True, chord_tolerance_mm=asked),
                    ) as run:
                        report = run.export(accept={"unchecked_machine"})
                        manifest = run.posting_manifest()
                    self.assertEqual(manifest["lowering_policy"]["chord_tolerance_mm"], expected)
                    self.assertEqual(report["material"]["gouge"]["assessment"], "within_tolerance")
                    self.assertEqual(report["findings"], ())

    def test_machine_tolerance_no_looser_than_setup_is_byte_identical_to_main(self):
        import hashlib
        from camlib.post import post_program

        plan = job(profile=ROUNDED, tolerance_mm=0.001).plan()
        for name in ("fanuc_lathe_post", "centroid_lathe_post"):
            machine, post, decoder = self.lathe_post(plan, name, tolerance_mm=0.001)
            with self.subTest(post=name):
                released = plan.job.post_nc(
                    "lathe", machine=machine, post=post, decoder=decoder, accept={"unchecked_machine"}
                ).text
                self.assertEqual(
                    hashlib.sha256(released.encode()).hexdigest(),
                    ROUNDED_EQUAL_TOLERANCE_SHA256[name],
                )
                bare = "".join(c.text for c in post_program(plan.program, machine, post=post, decoder=decoder))
                equal = "".join(
                    c.text
                    for c in post_program(plan.program, machine, post=post, decoder=decoder, setup_tolerance_mm=0.001)
                )
                looser = "".join(
                    c.text
                    for c in post_program(plan.program, machine, post=post, decoder=decoder, setup_tolerance_mm=0.01)
                )
                self.assertEqual(equal, bare)
                self.assertEqual(looser, bare)

    def test_setup_tolerance_validation_and_chord_rules(self):
        from dataclasses import replace
        from camlib.post import post_program
        from camlib.posted import PostedRun

        plan = self.grooved_barrel(tolerance_mm=0.001)
        machine, post, decoder = self.lathe_post(plan, "fanuc_lathe_post")
        for bad in (0, -0.001, float("nan"), float("inf"), 0.5, True):
            with self.subTest(bad=bad), self.assertRaisesRegex(ValueError, "setup_tolerance_mm"):
                list(post_program(plan.program, machine, post=post, decoder=decoder, setup_tolerance_mm=bad))
        # A chord tolerance exceeding machine.tolerance_mm / 2 is still refused
        # even when setup_tolerance_mm is tighter than machine.tolerance_mm.
        with self.assertRaisesRegex(ValueError, "at most half the output tolerance_mm"):
            list(
                post_program(
                    plan.program,
                    machine,
                    post=post,
                    decoder=decoder,
                    lowering=LoweringOptions(native_arcs=True, chord_tolerance_mm=0.006),
                    setup_tolerance_mm=0.001,
                )
            )
        # A tighter caller chord tolerance is preserved, not widened to setup/2.
        chunks = list(
            post_program(
                plan.program,
                machine,
                post=post,
                decoder=decoder,
                lowering=LoweringOptions(native_arcs=True, chord_tolerance_mm=0.0002),
                setup_tolerance_mm=0.001,
            )
        )
        self.assertEqual(chunks[0].data["lowering_policy"]["chord_tolerance_mm"], 0.0002)
        # PostedRun refuses an explicit setup_tolerance_mm that disagrees with turning.
        config = plan.job.compile().setup("lathe").config
        with self.assertRaisesRegex(ValueError, "differs from the turning setup"):
            PostedRun(
                replace(plan.program, revision=config["revision"]),
                machine=machine,
                stock=config["stock"],
                post=post,
                decoder=decoder,
                sweep=config["sweep"],
                turning=config["turning"],
                setup_tolerance_mm=0.002,
            )


if __name__ == "__main__":
    unittest.main()
