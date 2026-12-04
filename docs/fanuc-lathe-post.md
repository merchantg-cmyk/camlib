# FANUC lathe post (G-code system A)

[`examples/fanuc_lathe_post.py`](../examples/fanuc_lathe_post.py) writes
lathe setup programs for FANUC T-series lathes (0i-TF and similar) in G-code
system A, and reads its own output back for checking. Reference: Autodesk's
FANUC Turning post (`fanuc turning.cps`, revision 44226) for the program
structure and words; FANUC's manual for your control (e.g. B-64604EN) and the
machine builder's documentation are the authority for the premises below.

```python
import math
import fanuc_lathe_post as f

header = job.compile().setup("lathe").program_header()   # a lathe Setup
tools = tuple(ToolSetting.for_tool(t, number=i, length_register=i,
                                   position_after_mm=header.initial_position_mm)
              for i, t in enumerate(header.tools, 1))
# camlib assumes nothing about the machine: declare it.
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
)
machine = f.define_machine("Lathe", tools, max_spindle_rpm=4000, program_number=1001, **declared)
nc = job.post_nc("lathe", machine=machine, post=f.FanucLathePost,
                 decoder=f.FanucLatheDecoder).text
```

| Item | Output | Premise |
| --- | --- | --- |
| Framing | `%`, `O1001` … `M30`, `%` | |
| Header | `G21 G18 G98 G97 G40 G80`, `M5 M9`, `G54` | System A: no `G90` (it is the diameter cutting cycle; X/Z absolute, U/W incremental); no G52 local system, nose-radius compensation or path smoothing active |
| Tool | `T<tt><oo>` (`T0101`) | Offsets touched off on a diameter and a face (the program moves the imaginary tip); each tool parked at the job's start position for its change. Where the change leaves the new tool is declared, see [Tool change](#tool-change) |
| Spindle | `M3 S<rpm>`, or `G50 S<max>` then `G96 S<m/min> M3`; `G97` before an rpm again | |
| Feeds | `G99 F<mm/rev>` with `TurningSetup(feed_per_rev=True)`, else `G98` and `F` per minute | |
| Words | X diameters, `I` and `K` radius values (incremental); every dimensional word with a decimal point | Parameter DIA (No. 1006#3) for X |
| Rapids | `G0` along X or Z only | G00 may run each axis at its own rate (parameter LRP, No. 1401#1) |
| Threading | `G32 X Z F<lead>`, the lead to 4 decimals of a millimetre or 6 of an inch (`F0.076923` for 1/2-13 UNC) | Increment system IS-B (3 decimal mm, 4 decimal inch axis words): its lead range, "Metric input 0.0001 to 500.0000 mm, Inch input 0.000001 to 9.999999 inch" (B-64604EN-1/01, 3.2, Table 3.2 (a), p. 25). Another increment system: declare `thread_lead_decimals` from the control's manual. Inch leads are F, not E, in this program format (same manual, 4.1.2.1, p. 40) |
| Nose compensation | `TurnFinish(compensation="wear")`: `G1 G42 X Z F` on the entry, `G1 G40 X Z F` on the retract (G41 inside) | The offset's R holds only the wear, its T the tip direction |

Finishing follows the profile's arcs, and the nose rolling round sharp
corners, with `G2`/`G3` blocks (`TurnFinish`, `TurnBoreFinish`). An arc
turning from +Z toward +X is `G3`, the other way `G2`: counterclockwise and
clockwise seen from +Y of the right-handed X, Y, Z system (FANUC operator's
manual, circular interpolation G02/G03 in the ZpXp plane). X is a diameter
and `I`, `K` are radius values from the start to the centre. Premise: X+
points from the spindle axis toward the tool (a rear turret as drawn in the
manual, or a front turret whose picture is mirrored; the words are the
same). Check the direction on your machine before cutting.

## Tool change

The `T<tt><oo>` word is written the same whatever the machine does with it.
Where it leaves the new tool's controlled point is the machine's own, and is
declared on the setup and the machine (see
[Lathe tool changes](operations.md#lathe-tool-changes)):

| At `T<tt><oo>` | Setup | `define_machine(...)` |
|---|---|---|
| The new tool's controlled point arrives where the old one's was parked (the job's start position) | `tool_change=None` (the tip kept) | `"table"` (the default here), each `position_after_mm=header.initial_position_mm`, as above |
| No axis moves and the new offset applies: the point moves by the difference of the two tools' offsets | `TurnToolChange.carriage_kept()` and each `TurnToolSetting.carriage_to_tip_mm` | `tool_change_position_mode="preserve_carriage"`, each `ToolSetting.carriage_to_tip_mm` |
| The same, with the offsets only in the control's offset table | `TurnToolChange.carriage_kept(tip_within_mm=(radius, z))`: one bound on how far any tool's tip can be from any other's | `tool_change_position_mode="preserve_carriage"`, `tool_change_tip_within_mm=(radius, z)` |
| The carriage is at a fixed machine position | `TurnToolChange.machine_position(radius_mm, z_mm)` and each `carriage_to_tip_mm` | `"table"`, each `position_after_mm=change.tip_mm(setting)` |

Which of these your control and turret do (how the geometry offset is
applied, and whether the tool-change routine moves an axis) is in FANUC's
manual and the machine builder's documentation: check it there, camlib
assumes none.

With `tool_change_tip_within_mm` each `T<tt><oo>` after the first is
followed by the rapid of the new tool's tip to the job's start position
(`T0202`, then `G0 X120. Z80.`): the one rapid here that may move both
axes at once. The new tool has been checked everywhere
within the bound of where the old one stopped, and so on every path that
rapid can take (see
[The carriage kept within a stated bound](operations.md#the-carriage-kept-within-a-stated-bound)).
Read back, any other block after the `T` word is refused.

Arcs need exactly consistent words (`radius_tolerance_mm=0`) within
`min(machine.tolerance_mm, setup.tolerance_mm)`: an arc that cannot be written
within that bound is refused at posting, or becomes checked line segments with
`LoweringOptions(native_arcs=True)` (whose `chord_tolerance_mm` is capped to
at most half that bound), or `LoweringOptions()` for lines only. No controller
connection; verify on the machine before cutting.
