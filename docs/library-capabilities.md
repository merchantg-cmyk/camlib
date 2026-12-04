# Capabilities and limits

What camlib does, what it checks, and where its responsibility ends.

## Inputs and outputs

You supply a job: stock (a box, or any solid as a closed triangle mesh), a
work frame, tool assemblies and an ordered list of operations. Geometry is either authored directly (planar line/arc regions with
islands, hole centres, triangle-mesh surfaces with a stated error) or extracted
from CadQuery solids with the optional adapter. A solid alone does not choose
operations, tools or workholding; you do.

camlib produces typed motion (lines, arcs, helices) with operation and tool
identity, simulated stock removal streamed alongside it, check results, the
finished stock as a closed mesh (approximate, containing all remaining
material), and G-code through a Python postprocessor. It never connects to a machine.

## Operations

See [Operations](operations.md) for parameters. Summary:

| Operation | Scope |
| --- | --- |
| Facing | Rectangular stock top; flat mills and declared indexable face/high-feed mills; zig-zag or one-way; explicit or opt-in automatic X/Y; round clamps and other limits that reach the passes, its rows stopped at them and linked at depth, with a climb pass along each limit's edge |
| Pocket / rest pocket | Line/arc regions with islands; plunge, helical, ramp (zigzag along the path) or stock-edge entry; rest pocket cuts only what the simulated stock still holds |
| Adaptive pocket | Engagement-limited clearing with an opt-in hard corner cap; helical or ramp entry into enclosed material |
| 3D roughing / rest roughing | Layered clearing above a mesh part: raster, offset, adaptive (stock-edge, helical or ramp entry); air passes can be omitted |
| Contour | Outer walls and/or hole walls of a part: climb (default) or conventional, tangent leads, wear compensation (G41/G42), holding tabs (triangle or rectangle; spread evenly or at given points), ramp entry around the loop |
| Silhouette of a mesh part | `Engine.silhouette_region`: the part's plan-view outline at or above a depth as a planar region with a stated error bound, for `Contour` and the other 2D operations |
| 3D finishing cutters | Ball (all patterns, certified error), flat and bull-nose (raster, spiral, radial, project, waterline; exact contacts, proven no-gouge moves, sampled error) |
| Parallel / spiral / radial / project / pencil / scallop finishing | Mesh surfaces; zigzag or one-way parallel rows; slope (contact-angle) limits; rest finishing from the stock model |
| Waterline, ramp finishing | Constant-Z contours, or one continuous descent per level (`ramp=True`); steep-and-shallow pairs waterline with parallel or spiral |
| Flat-area finishing | Horizontal faces of a mesh part at their exact heights, flat end mills |
| Morph, flow | Passes between two guide curves; CAD face parameter lines (CadQuery) followed with Project |
| V-carve | Maximal inscribed disks along the outline, sharp corners, overcut-checked between samples |
| Machining limits | Avoid areas (clamps, fixtures) with a top height and containment regions, for every operation: region operations plan around them, profiles lift over them, finishing leaves out what is not proven allowed, holes/slots are refused; rapids and links checked |
| Drilling, pecking | Tip or full-diameter depth; full-retract or chip-break pecks; bounded caller-declared decreasing explicit pecks; dwell at depth (G4 or G82); canned G81/G82/G83/G73 with G98 or opt-in G99; R-plane XY travel requires scene and stock Clear before commit; bounded hole ordering with optional nearest-neighbour multi-start and fixed final hole; original final clearance exit and export gates |
| Reaming, boring | Feed out (G85), dwell (G89), spindle stop and rapid out (G86) or fine boring with an oriented stop and shift (G76, or M19 and explicit moves), as canned cycles where declared; pilot hole proven open first; every shift proven inside the bore |
| Bore milling | Helical full-hole clearing |
| Trochoidal slot | Straight slots, or along a centreline of lines and arcs; width between 1x and 2x tool diameter |
| Thread milling | Internal/external helical threads; hole or boss proven in the stock first |
| Tapping | Rigid right- and left-hand tapping cycles (G33.1 under M3/M4, or G84/G74 and G80 where declared); drilled hole proven first |
| Chamfer | Top edges, depth from the chamfer tool's angle and tip; stepped widths, leads |
| Deburr | Horizontal edges of a finished part (every upward-facing face's boundary) and straight sloped edges (ball-end mill), every convex edge accounted for in the report; chamfer mill (chamfer break) or ball-end/bull-nose mill (arc break sized by leg or by the fillet it stays inside); next to vertical or drafted walls (chamfer mill), tangent fillets reported as already broken; the rest of the part proven untouched (whole tool assembly); unreachable and concave stretches reported |
| Trace / engrave | Open or closed line/arc paths at depth, no radius offset; or the cutter beside an open path (left/right side offset) |
| Undercut | T-slot, keyseat, lollipop and dovetail cutters along paths at one depth under material, entering and leaving through proven-open columns; tri-dexel stock |
| Supplied toolpath | `SuppliedToolpath`: the caller's own line/arc/helix moves with their feeds, run unchanged between planned operations through the same stream (stock handed on, per-move checks, material check, export gate, posting and decoding); camlib adds only the rapid travel to the first point; malformed moves refused by index; stock contact checking required; three-axis milling only |
| Feeds and speeds | `cutting_data`: rpm and feed from surface speed and feed per tooth, chip thinning, ball effective diameter |
| Probing, tool setting | Surface, outside and inside corner, bore, boss, pocket and web cycles that correct a work offset, and tool length and diameter on a declared tool setter, with a `ProbeTool` (stylus ball, stem, body); protected positioning, measuring moves checked clear until `search_mm` before the expected contact; stock never changed; what is stored recorded as a premise |
| Plasma and laser cutting | Sheet parts with holes: kerf compensation (computed, G41/G42 wear, or applied by the controller from the written part side: `compensation="control"`, its offset replayed from the posted words with both corner joins proven clear), leads from the scrap (line-arc of any sweep, arc, straight at an angle or in line with the edge, in-line at a corner along both edges' extensions), overcut or negative overburn, pierce clearance (center pierce in small holes), inner features and nested parts first, small-hole feed and THC off, micro-joints, common-line cutting of parts one kerf path apart (pairs and rows, opt-in), fixed or programmed pierce/cut heights; every lead, kerf path and pierce proven clear of the parts; sheet simulated cut through |
| Sheet nesting ([nesting](nesting.md)) | Copies of parts with holes and arcs placed on a sheet or remnant by bottom-left fill, with declared kerf, leads, part spacing, edge margin, rotations, mirror and quantities; parts in holes of other parts; optional seeded search of the order; deterministic; the distances between parts and to the sheet edge proven by an independent closed-form check; parts that do not fit refused or listed. A heuristic: no claim of the densest nest |
| Turning (lathe) | Facing, outside roughing (axial passes, every diameter left at its allowance, tapers and fillets in steps; behind a larger front, type II: along the profile over it and down to each pass, within what the insert can follow, bridging a dip such as a groove it cannot follow and reporting it left), finishing, external, internal and face grooving, parting off (each blade held to its declared depth below the walls it cuts), external and internal single-point threading, drilling on the axis (pecks), inside roughing and finishing (boring bars) of a turned profile and bore with insert/holder/bar geometry, the holder's body also from a supplied model (`TurningToolModel`: a mesh with its error, a declared placement and a cross-check against the declared insert); every move checked against the part, its bore, the stock and the chuck; axisymmetric stock with outer and inner bounds; constant surface speed (G96 with its G50/D limit) and feed per revolution (G95/G99); G18 output, finishing arcs (fillets, ball ends, the nose rolling round corners) as native G2/G3, radius or diameter X, T0101 words; a declared tool change (`TurnToolChange`: the tip kept, the carriage kept with each tool's declared offset from the carriage or within one stated bound for the tool post, or the carriage at a machine position), each tool planned, checked and decoded from where its change leaves it; a lathe setup is an ordinary `Setup` streamed like every run (per-move stock, playback with partial moves, cancellation, posted replay on the stock) with a material check (leftover material against the part) after each operation |

Turning uses the supplied insert profile for cutting and clearance checks.
See the [turning insert premises](operations.md#turning-insert-premises).

A part turned in two chuckings is two lathe setups
([second chucking](operations.md#second-chucking)): a declared grip
(`ChuckGrip`) lets the chuck face sit along the part and is checked against
the stock; the second setup's stock is what the first left, turned end for
end (`TurnStockSpec.from_turned`; a stepped blank is declared the same way,
as `TurnStockSection`s); `TurnRough` and `TurnFinish` take the stretch of
the profile each chucking turns (`z_from_mm`, `z_to_mm`) and report the
rest as left, from a bar of any diameter over the part (a finishing pass
that ends against standing stock feeds out along X to above it before any
rapid); a cut that would reach the jaws is refused by name.
`turning_section` reports a hole in the chuck-side end (`back_bore`)
instead of refusing the part.

[Indexable mills](indexable-geometry.md) use mounted annular cutting profiles,
separate noncutting bodies and declared depth/entry limits. They support Facing,
Pocket, raster/offset Roughing, exterior-entry Contour without tabs and supplied
paths. Their actual shoulder and curved-floor residual reaches the stock and
material checks. Adaptive clearing and linear cutting ramps refuse these tools.

Not supported: undercuts,
4th/5th axis. Unsupported tool/operation
combinations and impossible dimensions are rejected before any motion.

## Linking and heights

- Every operation starts and ends at `clearance_z_mm`, travels at
  `retract_z_mm` and changes from rapid to feed at `feed_z_mm` (stock top <
  feed ≤ retract ≤ clearance), so rapids at these heights cannot touch stock.
- Straight-up retracts are rapids by default. Each is proven clear from where
  the cut left the tool and by the stock's whole-cell bounds, so a lift beside
  a wall it just cut feeds through the stock beside it, to the highest
  whole-cell bound within reach of the tool, and rapids from there
  (`Setup(rapid_retracts=False)` keeps them all fed).
- Pocket links stay at depth only through stock proven cleared, when faster
  than leaving, or up to `max_stay_down_mm`.
- `Setup(tool_change=ToolChangePosition(...))`, `ToolChangeTable(...)` or
  `ToolChangeInPlace()` declares where a new tool arrives (M6 to Z home, each
  tool's table pose, or the spindle staying where it was);
  its first move is checked like any rapid, and posting refuses a setup that
  disagrees with the machine.
- `Setup(end_position=EndPosition(gauge_z_mm=..., xy_mm=...))` ends a milling
  program at a stated position: a Z rapid to the gauge height, then an XY
  rapid, checked, posted and decoded like any move; none is assumed.
- `ToolChangeInPlace(retract_gauge_z_mm=...)` plans a Z retract to a stated
  spindle gauge height before every tool change in place, as an ordinary
  checked, posted and decoded rapid; no retract is assumed without it.
- Avoid areas and containment regions apply to every operation and to every
  rapid and link.

## Geometry

- Planar regions keep exact arcs where possible. Offsets and booleans report
  their approximation error.
- Before an offset that shrinks the machinable area, boundaries are simplified
  conservatively (at most 0.002 mm, only ever shrinking the machinable area)
  so that dense, noisy outlines from tessellated CAD or mesh slices offset
  correctly. Arcs too shallow to matter that bulge out of the area (the
  micro-arcs a faceted shadow grown with round joins has at every corner) are
  taken as their chords first, so such outlines are simplified too. The
  amount used is reported and added to the error budget.
- Every pocket/roughing tool-centre path is checked against the **original**
  boundary before motion is produced; a construction error fails the operation.
- 3D surfaces are treated as a part seen from above (a height map with a
  protected base). Parallel and waterline finishing complement each other;
  neither guarantees every surface is reachable. Sharp valleys, steep walls and
  tool size leave material, which remaining-stock reports show.

The CadQuery adapter exports planar faces (lines, circles, and bounded
approximations of ellipses/B-splines) and surfaces made of planes, cylinders,
cones, spheres, tori, extrusions, and B-spline and Bezier surfaces (polynomial
or rational, periodic, with poles, trimmed). Load STEP/BREP in CadQuery first;
camlib does not parse STEP.

A solid's mesh (`export_surface_mesh`) is watertight and comes with a proven
`surface_error_mm` no larger than the `max_error_mm` asked for. For a spline
face the proof is a bound on its second derivatives from the control nets of
its Bezier patches, taken over pieces of each patch no larger than the facet
in question (Filip, Magedson and Markot, "Surface algorithms using bounds on
derivatives", CAGD 3, 1986; the engine's `surface::spline_bounds`), and each
trim chord is bounded by the control polygon of the trimming curve's own
span. The mesh has about twice the facets of the kernel's own (unproven)
triangulation at the same deflection. What the adapter does with a spline
solid, and reports in the mesh's `source`:

- A face that is only C0 along a knot line (a crease, or a quadric the CAD
  system wrote as a NURBS with full-multiplicity knots), or the extrusion of
  a curve with such a knot, is divided there by the kernel into C1 faces that
  share the new edge (`faces_divided_at_c0`). The crease is then an edge of
  the mesh.
- A seam edge whose pcurves lean slightly from vertical or horizontal in UV is
  straightened on the adapter's private copy before meshing when the proven 3D
  move stays within the edge's tolerance (`seams_straightened`,
  `seam_straighten_error_mm`), charged to trim and surface error. Exact seams
  stay untouched; unstraightenable leaning seams are reported on mesher refusal.
- The solid's own tolerances (`cad_topology_error_mm`, twice the largest) are
  part of the error. A solid whose tolerances alone exceed `max_error_mm` is
  refused; a loosely toleranced import needs a larger `max_error_mm`, or
  healing in the CAD system.
- If the kernel's triangulation does not match a face's trims, camlib first
  checks for self-intersecting UV trim polygons (for example at a zero-angle
  tangent cusp, #360): offending curved chords are bisected at their mid
  parameter on the real CAD edge across all incident faces
  (`cusp_trim_bisections`) so the kernel can triangulate with the extra shared
  nodes. If a mismatch remains, the whole solid is triangulated again, finer,
  then with the tolerances of the adapter's private copy tightened
  (`tolerances_tightened_for_meshing`; the error still charges the original
  ones). A face is never meshed on its own: its edges would not be shared with
  its neighbours.
- Refusals name the face (`face 12 (BSPLINE, 48.300 mm2): ...`): a surface
  with no bound (a surface of revolution of a spline, an offset surface), a
  face no triangulation matches, or `max_facets` exceeded.

## Stock simulation and checks

Stock is a grid of columns with lower/upper height bounds. It models top-down
removal well and reports removed and remaining volume as bounds. It cannot
represent overhangs or enclosed voids. Cell size is independent of machining
tolerance. Display meshes are approximations, never evidence.

Stock given as a mesh (`StockSpec.from_mesh`) is converted conservatively:
each cell's upper bound is the highest point of the mesh over it, and material
is certain only where the column is solid from the box's bottom up, so an
undercut or void counts as possible material. A box given as a mesh is the
same stock as the box. `StockState.stock_mesh()` returns the stock as a closed
mesh of each cell's upper bound; it contains all the material that may remain
and says that it is approximate.

Milling setups can use tri-dexel stock instead (`DexelStockSpec`): three grids
of rays along X, Y and Z, each holding its possible and certain material as
intervals. It represents undercuts (a T-slot under a slot, material below
empty space) and resolves walls along the rays across them. The tool axis is
+Z (three-axis milling); the kernel also sweeps along the other stock axes
for indexed machining once orientations can be declared (#2, #5). Planners
and height-field checks read the run's height view (a valid height-field
bound of the same material), so three-axis jobs plan the same toolpaths on
either stock; the rays decide stock contact the height view leaves
uncertain. Tri-dexel runs take no regeneration cache. Memory and time
against the height field are in [Tri-dexel benchmarks](benchmarks-dexel.md).

Configured checks examine every line/arc/helix continuously (not just its
endpoints) against:

- the evolving stock (rapids must not touch it),
- fixtures (`Prism(role="fixture")`) and protected parts
  (`Prism(role="protected_target")`),
- cutter, shank and holder geometry,
- declared machine travel (one tip box, or the gauge line's travel with each
  tool checked at its own gauge length) and feed limits. Planned moves and
  the decoded words of the posted program are compared with travel by
  [one rule](python.md#the-travel-rule): a position on a limit is inside, a
  declared end is exact.

Also available:

- **Material checks** (`MaterialCheck(target, after_operation=...)`): the
  actual stock after an operation (or at the end) against the part, reporting
  gouges and remaining material. Every motion of the run is also proven
  against the part (surface or prismatic target), so cells along walls the tool ran
  tangent to are decided when `Options(comparison_tolerance_mm=...)` exceeds
  the mesh's surface error and the program's resolution (for example 0.005 mm
  at 3 decimals); the material record's `sweep_proof` says which motions were
  proven and which cells they decide. A stream resumed from its producer's
  checkpoint keeps that proof. The check's work budgets grow with the stock
  grid unless set; an incomplete check names the budget that stopped it.
- **Machine dynamics** (`MachineLimits`, `Machine.max_normal_accel_mm_s2`,
  `max_axis_feed_mm_min`): curve feeds that need more acceleration or axis
  speed than declared are reported; with a `MotionPolicy` the program can be
  time-estimated and its feeds scheduled (`Machine.schedule`,
  `schedule_post_feeds`).
- **Operation reports**: each operation reports what it did and what it
  left (remaining-stock estimates, dropped lengths, construction errors,
  link lengths).

Results are reported per move as clear, violation or uncertain. Anything not
configured is listed as not checked: the overall status is always
`"partial"`, never a blanket certificate. Checks report findings per move
while the run continues; exporting the machine-ready program (`job.post_nc`,
`run.export`) refuses it while any violation or uncertain result remains,
unless that kind is accepted on purpose (`accept={"uncertain"}`), and lists
the checks that were not configured. Machine checking is required by default;
missing coverage needs explicit `accept={"unchecked_machine"}`. A
[declared machine model](machine.md) checks head/table kinematics, convex
mesh fixtures, lathe equipment, machine-axis travel, rapid envelopes and
complete declared indexing routes against actual decoded output. Lathe
part/stock checks always run:
each move against the part, bore, chuck and stock as it is planned or
replayed, and the stock against the part (material) after each operation.

## Tolerances

All dimensions are mm. Manufacturing budgets are separate from numerical guards:

| Setting | Default |
| --- | --- |
| Posted path deviation (`Machine.tolerance_mm`) | 0.01 mm |
| Curve-to-line chord (`LoweringOptions.chord_tolerance_mm`) | 0.0025 mm |
| CAD source approximation | 0.005 mm |
| Parallel finishing path error / safety margin | 0.005 / 0.005 mm |
| Waterline contour error / safety margin | 0.01 / 0.005 mm |
| Boundary and rest budgets | 0.01 mm |
| Boundary simplification before erosion | 0.002 mm (conservative side only) |
| Numerical geometry tolerance (`tolerance_mm`) | 0.00001 mm |

The numerical tolerance is not a machine accuracy. Source error, path error,
post rounding, stock resolution, scallop height and stock-to-leave are
different quantities; setting one does not replace another.

## Posting

Machines and posts are Python; the named Haas NGC 2020 and Makera Carvera references, default post and declared dialects also
run in Rust, without Python, with byte-identical output
([Posting without Python](posts.md#posting-without-python-rust-webassembly)).
The engine handles units, modal state, work
frames, work and length offsets, tools, spindle/coolant, controller curve
capabilities and optional curve-to-line conversion, then independently decodes
the emitted text. Output precision defaults to 3 decimals (mm). See
[Postprocessors](posts.md). Physical execution (tool-change routines,
controller parameters, real offsets) is outside what camlib can check.

| Feature | Output |
| --- | --- |
| Arcs and helices | G2/G3 where the controller declares them and the rounded words stay within tolerance (spiral mismatch included); otherwise checked line segments |
| Dwell | G4 with the controller's unit and resolution, never shorter |
| Drilling and boring cycles | G81/G82/G83/G73 with G98 or G99; G85/G89/G86 and G76 with G98; G80 cancellation, decoded back into moves and checked |
| Rigid tapping | G33.1 (M3 right, M4 left), or G84 / G74 with feed or lead word; SINUMERIK 808D native `CYCLE84` (signed lead) |
| Lathe threading | G33 K<lead> or G32 F<lead> (spindle-synchronized), decoded back |
| Plasma and laser marking | `ThermalMark`: caller-supplied lines and arcs (part numbers, bend lines) traced with the beam in the machine's marking process, before the cut; marking feed, height, power and line width declared by the caller; every mark proven inside its part (or explicitly allowed on the scrap), parts with marks not yet cut, sheet left whole under a mark (the stock refuses a mark over cut sheet) |
| Lathe spindle and feed modes | G96 S (with G50 S or D limit) / G97, G95 or G99 F per revolution / G94 or G98, decoded back; per-move feed bounds checked |
| Cutter compensation | G41/G42 with the tool's D register (wear), G40: on their own line (LinuxCNC, Centroid) or in the lead move's block (FANUC, Haas) |
| Oriented spindle stop | M19 (declared per machine) for fine boring |
| Probing | LinuxCNC `G38.3` (protected, with a trip check) and `G38.2` with `#5061`-`#5063` into `G10 L2`/`L10`/`L1`; or Renishaw Inspection Plus `G65 P9810`/`P9811`/`P9812`/`P9814`/`P9815` (FANUC); decoded back into moves and checked |
| Edge starts (experimental) | `ThermalCut(edge_starts=EdgeStarts(...))`: off-sheet or earlier straight-kerf starts at cut height, checked against stock and counted separately from pierces. WinCNC supports declared native starts with independent decoding; other supplied posts refuse `BeamStart`. No physical-machine validation |
| Beam on/off, power | Plasma `M3 S1`/`M5`, laser `M4 S<power>` (GRBL laser mode) or `M3 S`, from the declared S at full power |
| Beam marking | Only as the machine declares it (`beam_mark`): the beam word at the marking power (lasers, GRBL laser mode), or the controller's declared marking and cutting process codes; QtPlasmaC: the machine's declared marking and cutting materials (`M190 P`/`M66 P3 L3 Q`). Decoded back, with the cutting process or power proven stated again before every cut |
| Torch height control | Declared on/off codes (e.g. `M63 P2`/`M62 P2`) |
| Tool changes | Table poses, preserved tip, preserved spindle position (the tip moves by the gauge-length difference), or Z home |
| Redundant codes | Omitted only where the tracked state proves them redundant |

LinuxCNC is the `GCodeDialect.linuxcnc()` dialect of an ordinary `Machine`.
Haas NGC 2020 also runs in Rust via the explicit `controller.name="haas_ngc"`
machine JSON contract; [Makera Carvera](carvera-post.md) uses `controller.name="carvera"`.
Both Python examples stay available. Remaining controller
subclasses require Python. Rust job replay does not yet support lathe setups.

Python controller posts (examples): GRBL 1.1h (laser mode `M4 S`), Haas NGC, Makera Carvera,
FANUC 0i-MB, FANUC lathe (G-code system A), LNC milling (LNC-M8000), Siemens 808D (native and ISO),
Centroid CNC12 (mill, lathe and plasma), LinuxCNC QtPlasmaC, WinCNC plasma.

## Streaming, replay and reuse

Motion and stock stream together with bounded buffers, cancellation, pause,
speed control and seeking. Mid-operation events (dwells, cycles, spindle
stops, compensation) stream with the motion. Jobs reuse unchanged operations
(`RegenerationCache`, size-bounded) and recompute what a change affects, with
dependencies between operations (`OperationNode(depends_on=...)`) and source
identities (`CadSource`). Finished runs can be [saved and
reopened](persistence.md), and a posted program can be replayed from its
decoded G-code.

## CAD input (CadQuery, optional)

- Planar regions from faces (`export_floor_region`), surface meshes from
  solids with a stated error (`export_surface_mesh`), `Roughing.from_solid`.
  The mesh of a solid is watertight: every facet edge is shared by two
  facets with identical end points, within a face and across the faces of a
  CAD edge (nodes on a CAD edge are points of the edge curve, and an edge is
  bisected in all its facets at once), with no zero-area facet. The stated
  error covers the distance between the edge curves and each face
  (`edge_weld_mm` per face in the mesh's `source`).
- `export_stock_mesh(solid)`: a planar-faced solid (blank, casting envelope) as
  a `StockMesh` for `StockSpec.from_mesh`.
- `flow_paths(face, ...)`: a face's parameter lines as XY passes for flow
  finishing.
- `turning_section(solid)`: the turned profile and bore of a solid of
  revolution about Z for a lathe setup (`TurningSetup.from_section`), proven axisymmetric by its volume.
- `tool_body_from_step(path, max_error_mm=, placement=, ...)` /
  `tool_body_from_shape(...)`: a turning tool's body from its maker's model
  (`TurningToolModel`), tessellated to a stated error, with a declared
  placement and a cross-check of the model's insert against the declared
  one; `step_mesh(path, max_error_mm=)` for a milling holder's envelope
  (`camlib.tools.holder_sections_from_mesh`). See
  [Tool bodies from a model](operations.md#tool-bodies-from-a-model).
- The host application (any CadQuery program) supplies solids and persistent references;
  the engine never parses STEP itself (the CadQuery adapter reads it).

## Size, memory and time

There are no caps on job contents: setups, operations, tools, scene bodies,
material stages, motion and layer counts, triangles, faces, hole patterns and
stock cells are limited only by the data formats (32-bit frame lengths and
stock cell indices) and by the machine. Operation lists must be finite
collections (a list or tuple, not an endless iterator).

Transport limits bound single messages, not jobs:

| Limit | Value |
|---|---|
| Posting batch (planned source segments per check/commit) | 64 |
| Authored typed events per `consume` batch | 4096 |
| Encoded post chunk | 512 KiB |
| One operation's external inputs (JSON) | 64 KiB |
| Strings in stream frames | 65535 bytes (u16 length) |
| Stream frames | 32-bit length |

- **Memory.** Large allocations are checked against the memory actually
  available before they are made: the smaller of the operating system's free
  memory and the process's cgroup limit (containers, `systemd-run -p
  MemoryMax=`). Set `CAMLIB_MEMORY_BUDGET_BYTES` to give camlib an explicit
  budget instead. A job that would not fit fails with an error naming what was
  too large (for example a stock grid or raster stroke set) and how to shrink it.
- **Untrusted input.** Lengths read from streams and saved files are never
  allocated up front; reads grow with the bytes that actually arrive.
- **Time.** Long work is bounded by cancellation, not by work caps. Streamed
  runs of every machine type (milling, thermal cutting and lathe setups:
  `Simulation`, `RecordedRun`, posted runs) stop when closed or cancelled
  (a lathe run's planner polls it before every move); posting takes a
  `camlib.post.Cancellation`.

## Reference

FreeCAD CAM ([pinned source](https://github.com/FreeCAD/FreeCAD/tree/920d14763241267340e755f3d3b6ece8ef60fa43/src/Mod/CAM))
was used as the reference for workflow (job → tools → operations →
simulation → post). This does not claim feature parity.
