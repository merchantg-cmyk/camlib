# Operations

All operations live in `camlib.operations`. Each is an immutable dataclass:
build it with keyword arguments, put it in a `Setup`, and the Rust engine
plans it. Units are mm, mm/min, rpm and degrees; Z values are absolute.

## Common parameters

Every cutting operation has these. Cutting data (feeds, spindle speed and
coolant) and the tool's T and H numbers depend on the tool, material and
machine, so they have no defaults: pass them as keyword arguments.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `id` | (required) | Unique name in the setup |
| `tool` | (required) | A `ToolAssembly` from the setup's tool list |
| `clearance_z_mm` | (required) | Safe height above everything, clamps included |
| `feed_mm_min` | (required) | Cutting feed |
| `plunge_mm_min` | (required) | Vertical entry feed (not on every operation) |
| `tolerance_mm` | 0.00001 | Numerical geometry tolerance (not a machining accuracy) |
| `spindle_rpm` | (required) | Spindle speed |
| `coolant` | (required) | `"flood"`, `"mist"` or `"off"` |
| `tool_number` | (required) | T number written to the program |
| `length_register` | (required) | H (tool length offset) register |
| `work_offset` | 1 | 1..9 → G54..G59.x |
| `retract_z_mm` | `clearance_z_mm` | Rapid travel height between passes (Pocket, RestPocket, AdaptivePocket, Roughing, Contour, Chamfer, Facing, TrochoidalSlot, Bore, Parallel, Spiral, Radial, Project, Waterline, Trace) |
| `feed_z_mm` | `retract_z_mm` | Rapid descent stops here and plunge feed begins; leaving a pass, feed changes to rapid here |
| `boundary_tolerance_mm` | 0.01 | Allowed construction error of offset boundaries (Contour, Chamfer, Bore, TrochoidalSlot) |
| `reverse` | off | Run the passes the other way: Facing and Parallel start each pass from the opposite end, Waterline cuts its contours the other way (`None` = from `cutting_sense`), Contour/Chamfer (`None` = from `cutting_sense`) reverse the loop direction |
| `one_way` | off | Parallel: cut every row in the same direction instead of alternating (see [Parallel finishing](#parallel-finishing-parallel)); Facing has `mode="one_way"` |

Heights follow the usual CAM convention: an operation starts and ends at
`clearance_z_mm`, travels between passes at `retract_z_mm`, and descends at
rapid only to `feed_z_mm`. Required order: stock top < `feed_z_mm` ≤
`retract_z_mm` ≤ `clearance_z_mm`; since the stock only loses material, rapids
at these heights cannot touch stock. Operations that do not support them yet
reject them with an error instead of ignoring them.

Straight-up retracts out of a cut are rapids by default, as commercial CAM
does. The engine converts a retract only when the stock proves it clear: it
starts exactly where the last cut left the tool, so that pose is already empty,
and the stock has no overhangs, so everything above it is empty too. Any other
retract stays at feed; after an undercut (a necked tool under a ledge) the
proof no longer applies and retracts stay fed. A retract also stays at feed
when the stock's whole-cell bounds alone do not show it clear: some cell
within reach of the tool stands above it where it starts (#430). That is the
case beside a wall the cutter has just cut, such as the end of a pocket's
wall loop or of an adaptive wall pass. The cutter stops short of the wall, so
the cells along it keep the wall's height. A check without the cut history
reads only those bounds: the machine check of an independent-axis rapid (G0
with each axis on its own) could not decide such a lift, and the program
could not be released. The operation then splits the lift (#441): it feeds
until the tool's lowest point is at the highest whole-cell stock bound within
reach of any part of the tool (holder included), and lifts from there to
`feed_z_mm` as a second retract. That one starts above every cell within
reach, so it becomes a rapid, and the machine check decides it. Where the
stock within reach stands at or above `feed_z_mm`, the whole lift stays at
feed. The stock-contact check, when configured, verifies each rapid again.
`Setup(rapid_retracts=False)` keeps every retract at feed, in one move.

## Machining limits: avoid areas and containment

Any operation can be limited to where it may cut:

```python
from camlib import AvoidArea, Limits, OperationNode, Setup

clamp = AvoidArea(clamp_footprint, top_z_mm=18)        # a PlanarRegion and its top
setup = Setup("top", stock, tools, (OperationNode(pocket), OperationNode(finish,
              limits=Limits(contain=window))), initial_position_mm, avoid=(clamp,))
```

- **Avoid areas** (`Setup(avoid=...)` for every operation, or per operation)
  keep the whole cutter out of the area's footprint while its tip is below the
  area's top: clamps, fixtures, features to leave alone.
- **Containment** (`contain=`) keeps the whole cutter inside a region while it
  cuts.

How each operation honours them:

| Operation | Behaviour |
| --- | --- |
| Pocket, adaptive, roughing | The region to clear becomes (region ∩ containment) − avoid areas, so the planner routes around them; a 0.02 mm clearance is kept from their edges |
| Facing | Limits that cannot reach the facing are left out and the native facing runs, move for move: avoid areas whose top is at or below `floor_z_mm`, and any limits every native move is proven clear of (setup jaws beside the stock, say). Limits that reach it keep the facing's own rows and stop each where the limits stop the cutter, link them at depth where a proven link exists, and finish with one climb pass along each limit's edge; every entry is a plunge with the whole cutter `entry_air_gap_mm` clear of the stock (a stretch no such entry or link reaches is refused, never plunged into). See [Facing round limits](#facing-round-limits). Choose an explicit X or Y axis and zigzag mode. |
| Contour, chamfer, trace | Blocked stretches of a loop are lifted over (to the highest avoid top, at least the retract height); blocked starts, leads and entries are refused, as is lifting with wear compensation |
| Parallel and its patterns, waterline, flat areas | Pass stretches whose cutter is not proven inside the limits are left out; the rest is cut as separate runs. Parallel and its patterns take `contain_by` (below) |
| Drilling, bore, reaming, tapping, thread milling, slots | A hole or slot whose footprint enters an avoid area or leaves the containment is refused, naming it |

A ball-end waterline under a containment contours its levels on the part of
the surface the containment can reach (#669): the surface cut to the
containment's box, grown by more than the ball's inflated radius and the
contour error, so a small feature on a large plate is not paid for by the
plate's rim and its other features at every level. Inside the containment
the level is the same one; its polyline can differ within `contour_error_mm`
from the one the whole surface gives, because the cell size a level is
proven at is chosen for the whole level. Every move is still proven against
the whole surface and the limits. The operation's report says so:
`contour_window` (`xy_mm`, and `facets` of `surface_facets`). A flat or
bull-nose waterline, and a surface wholly inside the window, are contoured as
before.

Every rapid and link is checked against the avoid areas; one that passes
through an area below its top is refused (raise the clearance or retract
height). Each check is a proof: samples must clear by at least half their
spacing, so nothing between samples can touch.

## Facing: `Facing`

Required: `floor_z_mm`, `stepdown_mm`, `stepover_mm`, `clearance_z_mm`.
Faces the whole rectangular stock top down to `floor_z_mm`, entering from
outside the stock. Options: `axis` (`"x"`/`"y"`), `mode` (`"zigzag"` or
`"one_way"`), `entry_air_gap_mm` (1), `edge_overlap_mm` (default 10% of the
tool diameter), `reverse`, `cutting_sense`. Rows step toward the high end of
the other axis, so one-way rows have the stock still to cut always on one
side: as with Parallel's one-way rows, along X they cut conventional and
along Y climb (clockwise spindle), and `reverse=True` swaps each.
`cutting_sense="climb"` or `"conventional"` sets `reverse` to match; it needs
`mode="one_way"` (zigzag rows cut both ways) and an explicit axis, and is
refused otherwise. Flat end mills and declared indexable face/high-feed
mills. Indexable rows use the profile's floor-cutting width, and each stepdown
must respect the assembly's maximum depth of cut. See
[indexable geometry and limits](indexable-geometry.md).

`bottom_allowance_mm` (#618) leaves floor stock for a finish pass afterwards,
the same name and meaning as on Pocket, Contour and Roughing. The passes face
down to `floor_z_mm` plus the allowance, which must stay below the stock top.
Stepdowns, the cutting-length check and the limits all use that raised floor.
The report's `target_z_mm` is the raised floor, and `bottom_allowance_mm`
repeats the allowance. None or 0 leaves no floor stock.

`pass_angle_deg` (#618) sets the rows' angle in degrees from +X, in place of
`axis`. 0 and 180 are `axis="x"`, and 90 and 270 are `axis="y"`, planned exactly
as those. Any other angle runs the rows along it, taken in 0..180, and steps
them toward the angle plus 90 degrees, as Parallel's angled rows do. One-way
rows then cut conventional and reversed rows climb, as along X.
- Each row spans its line's chord across the stock grown by the cutter radius
  plus `entry_air_gap_mm`, so it enters and leaves with the whole cutter that
  far off the stock, as along an axis.
- Two zigzag rows that meet on one side both run out to the furthest the
  grown stock reaches between them. The side link between them then keeps
  the same clearance.
- The rows cover the stock's extent across them, with `edge_overlap_mm` at
  both ends, as along an axis.
- Limits that reach the passes are planned round at an angle as along an
  axis (#631): the rows are laid out in a frame turned to the angle, stopped
  where the limits stop the cutter, linked at depth where a link is proven,
  and finished by a pass along each limit's edge. Each row's end away from
  the limits is where it crosses the stock grown by the cutter radius, the
  air gap and the guard with square corners, as the rows along an axis end.
  `axis="auto"` with an angle is refused.
- The report gives `pass_angle_deg`.

`axis="auto"` compares the complete existing X and Y routes (including entry,
retracts, overtravel and returns). Declare a positive `auto_rapid_mm_min` for
scoring rapids. The report gives the selected `axis` and `auto_axis_seconds`
in X, Y order. An unavailable axis has a null score and a reason in
`auto_axis_refusals`. If only one route can be planned, that route is used.
If neither can be planned, the operation reports the refusal. These are
nominal distance/rate estimates, with no acceleration
or controller effects, and a tie within 1 ns selects X. Python still defaults
to X. Automatic mode requires whole rectangular stock, refuses in-plane
limits that reach the facing (see the limits table above), and refuses when either route reaches the 100,000-motion
scoring budget. An explicit axis remains available for larger routes. Only
the selected route streams, through the same independent geometry and posting
checks. Scoring cannot establish fixture or machine clearance.

`engagement_band=(low, high)` (#24, unset by default) declares the band every
row's width of cut must lie in, as fractions of the cutter's floor-cutting
diameter, and lays the rows out for it.
- Without it the rows are `stepover_mm` apart from a first row that cuts the
  diameter less `edge_overlap_mm` (90% of the diameter by default), whatever
  the stepover.
- With it the stock's width across the rows is divided into the fewest rows
  that each cut one equal width, at most `stepover_mm`, the band's top and
  what the cutter still spans together with the edge overlap. The first row
  enters at that width, with the rest of the cutter off the stock; the last
  row, as always, runs `edge_overlap_mm` past the far edge.
- A width below the band's bottom is refused, naming the rows, their width
  and what limits it. Nothing is cut outside the band.
- The report gives `row_engagement_mm` and `row_engagement_fraction`;
  `row_pitch_mm` is then that width.
- It needs rows along X or Y (with a pass angle the rows cross the stock's
  corners at every width) and is refused with limits that reach the passes
  (the rows are stopped there and a pass follows each limit's edge at
  whatever width is left). `axis="auto"` works with it.
- The band is the caller's: camlib assumes no cutter data. A maker's rule for
  a face mill is a cutter diameter 20 to 50% larger than the width of cut
  (a width of 67 to 83% of the diameter), off centre, for a thick chip at
  entry and a thin one at exit ([Sandvik Coromant, Cutter path and chip
  formation in milling](https://www.sandvik.coromant.com/en-us/knowledge/milling/cutter-path-and-chip-formation),
  "Cutter position"). `engagement_band=(0.67, 0.83)` states that rule.

The Rust planner refuses exhausted motion IDs before emitting another move or
changing its position; IDs never wrap to zero during facing.

### Facing round limits

When avoid areas or a containment reach the passes (a clamp over the stock's
edge, say), the facing is planned as direction-parallel (zigzag) area milling
round them, as established practice does it (M. Held, *On the Computational
Geometry of Pocket Machining*, 1991; S. C. Park and B. K. Choi, *Tool-path
planning for direction-parallel area milling*, Computer-Aided Design 32, 2000):

- **Rows.** The plain facing's X or Y rows (same spacing and ends outside the stock), each
  stopped where the whole cutter would come within 0.02 mm of an avoid area
  (or of leaving the containment). Each depth pass goes round only the areas
  whose top is above it: an area lower than a pass's depth does not stop it.
  A stretch along which the whole cutter stays clear of the stock (its distance
  from the stock rectangle at least the cutter radius) cuts nothing and is
  left out, counted as `air_stretches_omitted`.
  With `reverse=True` the first chain at each depth prefers the high end of
  the first reachable row. The climb passes along limits keep their direction.
  Use `mode="zigzag"` and an explicit axis when limits reach the rows.
  One-way returns would leave stretches closed at both ends without the
  neighbouring row links that provide a proven entry.
- **Links.** The tool stays down from one row's stretch to a neighbouring
  row's when a straight step across the rows joins them clear of the limits:
  back along the row just cut to where the step clears them, across, and into
  the next row from its nearer end. A stretch that could also be entered from
  air is linked so only while the travel this adds to a plain zigzag link is no
  longer than the fed part of a retract and re-entry, `(feed_z - z) × (1 +
  feed / plunge)`, the rule pockets link by. Otherwise the tool lifts straight
  up and enters the next stretch from air.
- **Entries.** Every descent is vertical with the whole cutter
  `entry_air_gap_mm` clear of the stock, as in the plain facing. A stretch
  closed off at both ends is reached at depth along a neighbouring row; one
  that nothing reaches is refused with the stretch named.
- **Edges.** After the rows of each depth, the edge of each limit that brings
  the cutter over the stock is followed once with the material on the cutter's
  right (climb milling with a clockwise spindle), cutting what the stopped rows
  leave against it. A row stretch that runs from air up to that edge is cut on
  the way into it instead of with an entry of its own.

Every move is proven inside the limits before it is planned, with the proof
the run's link guard uses. The report's `strategy` is `facing_round_limits`,
and `around_limits` counts what was planned (`row_stretches`, `edge_runs`,
`entries`, `stay_down_links` and what was left out in air).
`unreachable_area_mm2` (also `nominal_uncovered_area_mm2`) is the stock top
area at the floor that no allowed cutter position reaches: the material the
limits leave standing, which a material check against the target reports.

## Pocket: `Pocket`, `RestPocket`

Required: `region`, `top_z_mm`, `floor_z_mm`, `stepdown_mm`, `stepover_mm`
(at most the tool radius), `clearance_z_mm`.

`region` is a `PlanarRegion`: outer boundaries with holes. **Holes are islands
that are kept.** Boundaries are polygons (`Boundary.polygon`) or line/arc loops
(`Boundary.circle`, or bulge vertices). Flat, center-cutting end mills.

Declared [indexable mills](indexable-geometry.md) also support Pocket and
raster/offset Roughing with exterior air entry or a permitted helix. Their
noncutting center prohibits plunging into stock. The material check uses their
actual swept profile, including shoulder and curved-floor residual; planar
guide coverage cannot establish a flat floor. Adaptive clearing refuses
these tools. Contour supports exterior air entry without tabs.

- Allowances: `radial_allowance_mm`, `bottom_allowance_mm` leave stock on walls/floor.
- Wall passes: `wall_passes=WallPasses(count, stepover_mm)` (#638), as on
  Contour, cuts `count` passes along the walls at every depth after that
  depth's clearing, `stepover_mm` apart, the outermost first and the last at
  `radial_allowance_mm`, to take the wall in light, even cuts. The clearing
  then stops `(count - 1) × stepover_mm` further from the walls. Each later
  pass starts where it comes nearest the end of the one before. The step
  between passes stays at depth only when it is short (at most four
  `stepover_mm`) and proven to keep the cutter off the walls; otherwise the
  tool leaves and enters again as between any other cuts. A pocket, or part
  of one, too narrow for the inset clearing is refused by name. Every pass
  keeps to the walls' check below. `count` is 1 to 64, and `stepover_mm` is
  at most the cutter diameter. None, or one pass, gives the single wall pass.
  The report gives `wall_passes` when there is more than one. `AdaptivePocket`
  refuses them, because it clears its own way to the walls.
- Direction: wall passes are climb milled with a clockwise spindle (pocket walls
  counter-clockwise, islands clockwise); `cutting_sense="conventional"` (or
  the engine's `boundary_clockwise=True`) reverses them. The interior raster
  runs both ways.
- Entry: `entry=None` plunges straight down (center-cutting tool required);
  `HelicalEntry(angle_deg=3, radius_mm=None, ...)` ramps in on a helix, written
  one full turn per G2/G3 block, turning as the walls are cut (counter-clockwise
  for climb unless its own `clockwise` says otherwise; before #618 an unset
  direction turned clockwise, conventional); `StockEdgeEntry()` enters from outside the
  stock where possible, helical otherwise; `RampEntry(angle_deg)` ramps in
  along the cutting path (see [Ramp entry](#ramp-entry-rampentry)), the entry
  for slots and narrow pockets a helix does not fit.
- Heights: `retract_z_mm` (travel between passes) and `feed_z_mm` (where rapid
  approach changes to plunge feed, and where leaving a cut changes from feed to
  rapid). Both default to `clearance_z_mm`, the most conservative behaviour.
  Required order: stock top < `feed_z_mm` ≤ `retract_z_mm` ≤ `clearance_z_mm`.
- `RestPocket` cuts only material left by earlier operations (it reads the
  simulated stock), typically with a smaller tool. `rest_tolerance_mm` (0.01)
  is how much leftover is ignored. A cell that straddles a wall can still
  report material after its lower portion was cut. When a cell check cannot
  omit a stroke, the planner also checks the complete cutter sweep against
  committed cleared columns at the same height allowance. The report counts
  these extra omissions in `rest_history_skipped_strokes`. Unproven strokes
  stay in the plan, including when the clearance query budget runs out.
- An entry comes straight down, or starts its helix or ramp, from the lowest
  height at which the cuts already committed (by this or an earlier
  operation) prove the whole tool clear of stock, so a level cut where an
  earlier operation has been does not come down again from the top. Each
  such proof has a work limit. One that reaches it proves nothing: the entry
  then starts higher than it had to, which costs time and nothing else, and
  the report counts it in `entry_proofs_unresolved` (absent when zero).
- Links between separate regions (longer than ordinary stepovers) stay at
  cutting depth only through stock proven already cleared, and only when that
  is faster than leaving at `feed_z_mm` and plunging again (the default) or up
  to `max_stay_down_mm` (0: always leave). A `feed_z_mm` just above the stock
  makes leaving cheap: in a corner rest pass after a 6 mm pocket it cut
  feed-rate links from 2178 mm to 58 mm.
- `rows_by_area=True` (`Pocket`, off by default; #25) cuts the raster rows
  area by area. By default each row is cut whole before the next, so a row
  an island splits is finished with a lift over the island: one retract and
  one plunge for every such row at every depth. With `rows_by_area`, after
  each row piece the tool steps to the nearest uncut piece a stepover link
  reaches, so the rows beside an island are cut in one stay-down run on each
  side (the zigzag decomposition of M. Held, *On the Computational Geometry
  of Pocket Machining*, LNCS 500, 1991). Where no piece is in reach, the
  next run starts at the first uncut piece in row order.
  - The row pieces cut, their heights and the wall passes are the same;
    only the order and sense of the pieces change, and the stock removed is
    identical.
  - A link is the stepover link every pocket uses: at most four stepovers
    between its ends and inside the region whole (the cutter, the radial
    allowance and the construction guards, from the original boundary).
    Beside a curved island the straight line between two row ends is a chord
    of the wall's offset and would cut into the wall, so there the link goes
    in legs along the axes: back along the row, across, and along the next
    row, each leg checked the same way. A step no such link fits is a
    retract, as before.
  - The report gives `row_runs`, the stay-down runs at each depth.
  - A `RestPocket` and an `AdaptivePocket` order their own passes and refuse
    the option.
  - Measured on the benchmark's pocket round a round island (`pocket`
    against `pocket-rows-by-area`, same build): plunges 48 to 12, retracts
    96 to 24, air cut 240.0 to 66.8 mm, rapid travel 897 to 348 mm, cycle
    530.0 to 366.2 s; at a 0.4 mm stepover and 0.25 mm stepdown
    (`pocket-dense`): plunges 1216 to 128, cycle 12328.7 to 7614.1 s. The
    removed volume and the leftover bounds are the same in both.
- `link_feed_mm_min` (`Pocket` and `RestPocket`, unset by default; #645):
  a horizontal link at depth feeds at this rate where it is proven clear of
  stock. That is either wholly outside the stock's box with the whole tool
  assembly (as raster roughing's exterior links), or a line or XY arc whose
  cutter footprint the committed stock's whole-cell bounds prove clear
  (`Stock::may_remove_material`, with material no thicker than 16 tolerances,
  at most 0.1 mm, counted as none). Every other link keeps its feed, and a
  proof that runs out of work keeps it too. It needs committed stock, as a
  job run has: a plan made without stock refuses it. It must be finite, at
  least `feed_mm_min` and at most 1000000 mm/min. The report counts the
  links as `exterior_links` and `cleared_links`, with `cleared_link_mm`.
  Where it helps: a pocket open through the stock links its passes past the
  stock's ends, and a rest pocket travels along walls the larger tool
  cleared. In a closed pocket each link between passes cuts the step to the
  next pass, so none is proven and those feeds do not change.

Every planned tool-centre path is checked against the original region before
any motion is emitted: if geometry construction ever went wrong, the operation
fails instead of cutting into an island or wall.

**What a pocket operation cannot get into is refused** (`Pocket`,
`RestPocket` and `AdaptivePocket` on every path strategy; #250). A pocket
operation is asked to clear its region, so it never leaves part of it
without a word:

- **An area no entry reaches refuses the operation.** That is a part of the
  region the cutter fits in, with material in it, that the operation's entry
  cannot bring the cutter down into: no helix of the entry's radii fits
  (`Pocket`, `RestPocket`; a plunge, `entry=None`, always fits); for
  `AdaptivePocket` no place in that connected area of tool centres is clear
  of material to enter from and no helix the entry allows fits (a helix the
  policy forbids, `StockEdgeEntry(helix=None)`, is no way in), or the area is
  tighter than the planner resolves (below). The message names the operation, a tool-centre
  position in the area, the area's extent, what was tried (the helix
  radii and what the area leaves) and the options: another entry
  (`RampEntry`, a plunge, a smaller helix), a smaller cutter, an earlier
  operation that opens a start there, or a region without that area.
- **A region the cutter fits nowhere in refuses the operation**, since it
  can do nothing it was asked to. (This used to be an empty plan with a
  `CamWarning`.) That includes a slot exactly the cutter's width (plus twice
  the radial allowance): the tool centres have only its centre line, no area
  to clear. Established CAM practice cuts a slot the tool's width as one pass
  with the tool centre on the path: cut it with `Trace` along the centre line,
  as the refusal says.
- `Pocket` and `RestPocket` refuse before any
  motion. `AdaptivePocket` plans from the stock, so it
  refuses when a level starts, before that level's first motion: for the
  first level that is before any motion of the operation.
- **Not refused:** a pocket with nothing left to cut, and the parts of a
  region the cutter cannot reach from where it does fit (corners, a part
  narrower than the cutter). Those are left and reported as the residual
  area (`geometric_residual_area_mm2`).

`Roughing` is different on purpose: see
[3D roughing](#3d-roughing-roughing-restroughing).

**A top below the remaining stock** (`Pocket` and `AdaptivePocket`, issue
#129). `top_z_mm` may be below the stock's original top when earlier
operations removed the material: the depth (and the cutting-length check) is
then measured from `top_z_mm`, and an `AdaptivePocket` plans its first level
from it (#344), so no level is deeper than `stepdown_mm`. Every stock cell
meeting the `region` must be at or below it, within the stock model's band
of 16 x `tolerance_mm`; the run checks this against the committed stock, so a
lower top needs the stock (an `AdaptivePocket` planned without it is refused).
Where stock inside that band stands more than `tolerance_mm` above `top_z_mm`
within the cutter's reach, the depths are measured from the highest of it
instead (`stock_top.reachable_upper_z_mm` in the report, #344), so no depth is
deeper than `stepdown_mm` below the stock model. Stock within `tolerance_mm`
of the top is at the top (#381): a flat cut at a height leaves the model's
upper bound its sweep guard (the run's sweep `tolerance_mm`) above it, and
each depth is placed a stepdown below the tip of the depth above, not below
that guard. So a pocket from a floor faced to exactly `top_z_mm` cuts whole
stepdowns, with no extra, nearly empty last depth. The floor is
checked against the authored top first. If the stock changes before the first motion and
stands higher than the top the depths were planned from, where the cutter
reaches, the run refuses. After the first motion, the next move requires the
complete preceding sweep to have been committed with the matching tool and
stock. A replacement stock may have refilled earlier levels even if its top
and generation still match; plan the operation again against that stock.
Stock may stand higher outside the region, for example a low
pocket beside a tall wall, when the tool assembly clears it:

- Before any motion, the neck, shank and every holder section are checked
  against that stock for every tool centre the cutter can occupy in the region
  and every tip at or above the operation's floor (plus bottom allowance).
  A section that would meet it refuses the operation with a typed reach
  refusal (below) naming the section, the obstruction's top and the depth.
- `clearance_z_mm` must then be above all remaining stock, and a planned move
  that leaves the region's tool centres below that height is refused.
- The plan's report gives `stock_top.outside_upper_z_mm` (the highest such
  stock) and `assembly_checked_cells`.

This is conservative (every pose at the lowest tip anywhere in the region);
configure stock-contact checking (`StreamChecks(stock_contact=...)`) to check
every move's assembly against the actual stock independently.

**Reach refusals are typed.** When a tool cannot reach the depth an operation
needs, the run raises `camlib.simulation.ReachRefused` (a `SimulationError`)
whose `refusal` is a `ReachRefusal`: `operation`, `tool`, `limit`
(`"cutting_length"`, `"neck"`, `"shank"` or `"holder"`, with
`holder_section`), `depth_needed_mm`, `depth_available_mm`, `top_z_mm` (the
material top the depth is measured from: the operation's top, or the
obstruction's) and `z_mm` (the lowest tip Z needed); `depth_needed_mm =
top_z_mm - z_mm`. Pocket, adaptive pocket, slot, contour, drilling, bore,
facing, chamfer, waterline, trace, parallel finishing and roughing layers
refuse their cutting-length depth this way, and pockets their neck, shank and
holder sections. Parallel finishing and waterline, when the remaining stock
stands taller than the flutes, refuse a feed move whose neck, shank or holder
section would meet that stock the same way (`z_mm` is the tip height the
obstruction was judged at: the move's lowest tip, or for a straight move the
lowest tip along the stretch of it within reach of the obstruction; the
message gives the obstruction's stock cell, which may hold the part itself:
the stock model does not tell remaining stock from the part). In Rust, `camlib::reach::ReachRefusal::parse` reads it from
the error text.

### Ramp entry: `RampEntry`

`RampEntry(angle_deg, min_length_mm=None, feed_mm_min=None)` enters by
descending along the pass the tool is about to cut, never steeper than
`angle_deg` to the XY plane, at the entry feed (`feed_mm_min`, default the
operation's `plunge_mm_min`). The pass is then cut at full depth, which removes
the sloped floor the ramp left. `angle_deg` is a fact about the tool and
material, so there is no default.

References:

- FreeCAD CAM's Ramp Entry dressup
  ([`Path/Dressup/Gui/RampEntry.py`](https://github.com/FreeCAD/FreeCAD/blob/9623213a59dd3cda20fb573f8295691af23b6b68/src/Mod/CAM/Path/Dressup/Gui/RampEntry.py),
  generator
  [`Path/Base/Generator/ramp_entry.py`](https://github.com/FreeCAD/FreeCAD/blob/9623213a59dd3cda20fb573f8295691af23b6b68/src/Mod/CAM/Path/Base/Generator/ramp_entry.py)):
  a plunge is replaced by a descent along "the path that comes after the
  plunge" over the XY length `plungelen / tan(angle)`. The pocket's one-leg
  ramp is its "Ramp Method 2" ("Travel at start depth along the path, for a
  distance required", then "Ramp backwards along the path at rampangle,
  arriving exactly at the bottom of the plunge"). On a path shorter than that
  length its ramp helper turns round at the end of the path and keeps
  descending ("going back-and-forth"), which is the pocket's zigzag. On a
  closed path its "Helix like path" method descends in whole loops,
  `max(ceil(height / pitch), ceil(height / length / tan(angle)))` of them
  (`pitch`: "Maximum height for each helix turn"), which is the contour's ramp
  with `stepdown_mm` as the pitch.
- Autodesk Fusion,
  [2D Pocket reference](https://help.autodesk.com/cloudhelp/ENU/Fusion-CAM/files/GUID67DC60DE-EE42-4BC4-B50D-B28D938D146E.htm)
  and
  [2D Contour reference](https://help.autodesk.com/cloudhelp/ENU/Fusion-CAM/files/GUID75B6821B-DE26-4E3B-AF10-4A54131CD9E4.htm):
  "Ramp Type" (Zig-Zag, Profile, Helix, Plunge, ...), "Ramping Angle (deg):
  Specifies the maximum ramping angle of the helix during the cut", and
  "Maximum Ramp Stepdown: Specifies the maximum stepdown per revolution on the
  ramping profile. This parameter allows the tool load to be constrained when
  doing full-width cuts during ramping."

Differences from FreeCAD, on purpose: camlib's zigzag gives every leg the whole
path at one equal slope (shallower than the angle) so the last leg ends at the
start of the cut, where FreeCAD keeps the angle and returns to the start at
depth; and camlib never leaves a plunge where no ramp fits (FreeCAD logs "plunge
will remain as such"): it refuses.

- **`Pocket`**: every descent into a level is a ramp (the first pass of the
  level, and every pass reached by a retract rather than a short link at depth).
  The ramp runs along that pass and the passes continuing it without a gap
  (lines, and arcs as helical arcs), and ends at the start of the pass. When
  the path is at least depth / tan(angle) long it is one leg at exactly the
  angle; when it is shorter the tool zigzags back and forth over the whole
  path, every leg at the same, shallower slope.
- **`min_length_mm`** is the shortest span the tool may reverse a ramp on. It
  has no default: neither reference defines one, and camlib assumes no cutting
  data. A one-leg ramp never reverses and does not need it; a pocket where a
  ramp has to reverse is refused until it is declared, and refused where the
  pass is shorter than declared.
- The first level's ramp starts at the pocket top. Each later one starts 0.01
  mm above the level before, at a point of the path that level has cut, and
  the planner requires the simulated stock to show that path cut before it
  descends straight to the start: the straight descent is through air, and
  every move below it is a ramp. The same holds on stock earlier operations
  have cut, and for a pocket whose `top_z_mm` is below the stock top.
- **`Contour`**: each loop is cut in one continuous descent instead of a pass
  per level. The tool comes down to the stock top at the lead-in point, leads
  in there, descends around the closed loop in whole laps to the floor (as many
  as keep the slope within the angle and each lap within `stepdown_mm`), then
  cuts one lap flat at the floor before the lead-out. A closed loop needs no
  reversal, so `min_length_mm` does not apply, and the tool never comes
  straight down into material. With `compensation="wear"` G41/G42 goes on over
  the lead-in at the stock top and stays on down the whole descent.
- In `Pocket` and `Contour`, ramp moves are `plunge` moves at the entry feed,
  swept through the stock like any other move.
- The pocket report gives `ramp_entries` and `max_ramp_angle_deg` (the steepest
  ramp made, never above `angle_deg`).
- **`RestPocket`** (`Pocket` with `rest_tolerance_mm`): what a rest pass cuts
  is known only from the stock, so each ramp is planned when its piece is
  about to be cut. It follows that run of leftover pieces only (a
  cutter-centre path proven inside the region), one leg or a zigzag as
  above: the guide beyond it may already be clear, and a ramp over it would
  run through air. It starts at the lowest height at which the committed
  stock proves the whole tool clear along that path (the committed cuts, or
  the stock's whole-cell bounds): the straight descent to it is through
  air, and the ramp starts no higher than the highest material under it. A
  piece whose path is proven clear down to the level is entered straight
  down. Where nothing is proven the ramp starts at the pocket top. Leftover
  pieces are often short (a corner a larger cutter left), so a rest pocket
  usually needs `min_length_mm`.
- **`AdaptivePocket`, and `Roughing` with `AdaptiveClearing`**
  (`path_strategy="engagement_front"`): the entries from air or from stock
  already cleared come first, as without a ramp. Material that is enclosed,
  which a `HelicalEntry` would bore into, is entered by a ramp instead:
  - along the longest straight path through the most open point of that
    material that keeps the cutter inside the region (directions a degree
    apart are tried; the path is then certified exactly against the region),
    no longer than one leg at the angle needs;
  - from the lowest height at which the committed stock proves the whole
    tool clear along the path, so the straight descent is through air and
    the ramp starts no higher than the highest material under its path: a
    level below one already cut starts on that level's floor, not at the
    pocket top (`ramp_clearance_mm` starts it that far higher, as it does a
    helix); a path proven clear to the level gets a straight descent
    (`air_entries`);
  - one leg where the path is long enough, a zigzag over the whole path
    where it is not (needs `min_length_mm`);
  - then one pass along the path flat at depth, which removes the sloped
    floor;
  - with the tool's sections above the flutes (neck, shank, holder) proven
    clear of the stock along the path at depth: above the stock, under no
    stock cell they could meet, or inside what the committed cuts emptied (a
    shank as wide as the cutter in what the levels above cut);
  - in a pocket barely wider than the cutter, what the pass after the ramp
    leaves beside the slot is cut from the slot at depth (a straight descent
    in the slot, proven clear, and a stroke across no longer than the cutter
    radius and four grid cells), not ramped into again through the air the
    slot left (`slot_side_entries`).

  The ramp and that flat pass are a full-width slot. They are entry moves
  (`lead`) at the entry feed, like a helix and the floor circle under it, and
  are **not** bounded by the engagement limit; the level's report counts
  them (`ramp_entries`, `ramp_legs`, `ramp_slot_mm`, `max_ramp_angle_deg`).
  Every cutting pass after them is proven within the limit, starting from
  the slot. A helix cuts less at full width (Sandvik, same page: "Circular
  ramping is always preferred to linear ramping (full slotting)"), so use a
  ramp where a helix does not fit: a pocket barely wider than the cutter. In
  Fusion's
  [2D Adaptive Clearing](https://help.autodesk.com/cloudhelp/ENU/Fusion-CAM/files/GUIDA73542E9-ED9C-4BD9-A87D-3A0ECA8BEB41.htm)
  the "Ramp Type" ("Specifies how the cutter moves down for each depth
  cut") likewise offers "Zig-Zag" beside "Helix".

Decisions (#219), with the reason:

- **A ramp entry does not lift the need for a center-cutting cutter**, on
  `Pocket` or anywhere else. No move of a ramped pocket comes straight down
  into material, but every ramp ends by turning back along the slope it has
  just cut: the flat pass after it, and each reversal of a zigzag. Sandvik
  Coromant,
  [Ramping: two axis linear and circular](https://www.sandvik.coromant.com/en-gb/knowledge/milling/milling-holes-cavities-pockets/ramping):
  "When feeding the cutter at the maximum ramping angle, it must be lifted
  distance h before changing direction. This prevents damage to the central
  part of the cutter body." That distance belongs to the cutter, and camlib
  has no data for it and assumes none. A flat cutter with
  `center_cutting=False` is refused with a `RampEntry` as it is without one,
  and the message says why.
- **`Roughing` with `OffsetClearing` or `RasterClearing` refuses a ramp
  entry.** Their layers are pockets open to the stock's edge: they enter at
  fitted places (beside the stock, or on a helix) that the order and the
  links of their passes are built on. A ramp along each pass has no such
  place, and it would ramp through the air beside the stock and through the
  air the layers above have cut (a layer's pocket starts at the stock top
  while the flutes span it). Use `AdaptiveClearing` for a ramp.
- **A `Contour` ramp with holding tabs stays refused.** A tab is a lift whose
  far side comes back down into the uncut loop at the tab's own slope (45
  degrees for a triangle, straight down for a rectangle). A tool that needs a
  ramp entry has a ramping limit, and those descents would break it; a tab
  with sides at the ramp angle would be far longer than its width (a 3 mm high
  tab at 3 degrees: 57 mm a side). The same holds for limits that block part
  of a loop.

Refused, before any motion:

- A pocket pass the ramp has to reverse on, with `min_length_mm` not set or
  larger than the pass. camlib does not plunge instead: the message names the
  pocket, the place and the level. A smaller angle does not help; use
  `HelicalEntry`, `entry=None` (plunge), a smaller cutter, or declare
  `min_length_mm` for the tool.
- More than 1000 zigzag legs or laps (an angle far too small for the path).
- A `RampEntry` with a cutter that is not center cutting (see the decisions
  above).
- `RampEntry` on a `Contour` with holding tabs, or with limits that block part
  of a loop: the tool comes back down from a tab or a lift steeper than the
  ramp angle. A `Contour` accepts no other entry type.
- `RampEntry` on `Roughing` with offset or raster clearing (see the
  decisions above).

Refused while running (the run stops and no program is written):

- A rest piece, or enclosed material in adaptive clearing, where no ramp
  fits: the path is shorter than the ramp needs and `min_length_mm` is not
  set, or is longer than the path; or, in adaptive clearing, the tool above
  its flutes is not proven clear along the path. The message names the place
  and the level. These cannot be refused earlier: where they are depends on
  the stock the run has cut by then.
- As a planner defect, should it ever happen: a `Pocket` ramp whose start the
  simulated stock does not show cut by the level above. The planner stops
  rather than descend straight into material.

## Adaptive pocket: `AdaptivePocket`

Same region and depths as `Pocket`, cleared with a bounded radial engagement:
no full-width slotting, for hard materials and high-speed toolpaths.
`retract_z_mm`/`feed_z_mm` work as for `Pocket`.

- **It follows the stock** (`path_strategy="engagement_front"`, the only
  planner; the orbit planners `disk_front` and `stock_front` were removed in
  #190 and their names are refused. A program saved earlier that chose
  `engagement_front` still reads: the orbit fields the earlier serializers
  wrote with it (`orbit_radius_mm` and its siblings as null,
  `boundary_tolerance_mm`, and an adaptive pocket's `clockwise`) are dropped,
  since the engagement front never used them. One saved without a
  `path_strategy` was planned by the old default, `disk_front`, and is refused
  with that reason):
  one depth level at a time, each pass runs along the boundary between cut
  and uncut stock inside the region, so nothing is cut twice. The region's
  boundary is a wall.
- **`stepover_mm` is the radial width of each pass**, at most the cutter
  radius. Its contact angle, `acos(1 - stepover / r)`, is the limit every
  cutting stroke is proven against (see `AdaptiveClearing` under
  [3D roughing](#3d-roughing-roughing-restroughing) for the proof and the
  report fields, which each level carries). A `max_engagement_deg` below that
  angle narrows the width further.
- **Corner engagement (#25):** for a pocket where a hard angle is required,
  use `AdaptivePocket(..., max_corner_engagement_deg=150)`. The limit
  (1–170 degrees) applies to horizontal cutting and stay-down links, including
  confined clearing and wall cuts handled at entry feed. A limit below the
  angle set by the stepover narrows the steering width. Both queries use the
  committed cleared sweeps. If a stroke cannot be proven within the declared
  limit, the planner refuses the operation. After a corner-cap refusal, the
  planner cannot emit more moves or complete its report, even if called again.
  The report records the requested limit and
  each layer's ordinary and confined upper bounds. Helices and descent ramps
  still use their qualified entry policies. Leave the option unset for the
  default behavior. `Pocket`, `RestPocket`, and the orbit strategies retain
  their own paths.
- **Entry:** each level enters by a helix into uncut material, with `entry`'s
  helix (`HelicalEntry`) or `HelicalEntry`'s defaults when none is given, and
  straight down only through stock the committed cuts prove is gone. With
  `entry=RampEntry(angle_deg)` it ramps in along a straight path instead (see
  [Ramp entry](#ramp-entry-rampentry)): the entry for a pocket too narrow for
  a helix.
- **Areas no entry reaches** are refused as for `Pocket` (see
  [above](#pocket-pocket-restpocket)). Here an area is a connected set of
  tool centres the planner can use. It has a way in where the cutter's
  whole disk is clear of material at one of them (an entry from air or from
  cleared stock, so an earlier operation that opens a start there is one),
  or where a helix the entry *allows* fits at its most open position on
  material; with neither (a slot barely wider than the cutter, or an
  enclosed area whose only way in is a helix `StockEdgeEntry(helix=None)`
  forbids) the level is refused when it starts. The planner admits its own
  entries and says so itself, naming the area, what it needs there and the
  options, rather than being refused by a check of a plan it never cuts.
  `entry=RampEntry(angle_deg)` ramps into such an area instead, and is
  refused by name where no ramp fits.
- **A slot only a little wider than the cutter** leaves it less play than
  the engagement front plans in: it steers on a grid (a twentieth of the
  cutter radius, or a fifth of the stepover if that is finer) and keeps
  tool centres about 1.9 cells further from the walls than the cutter
  radius, 0.19 mm with a 4 mm cutter. An area that tight with stock in it
  and no position the planner can use is refused the same way, with that
  figure; a `Pocket` follows the walls' exact offset and cuts it. A channel
  that tight which opens into a wider part of the region is not such an
  area: the level's wall pass follows the walls' exact offset into it and
  cuts it.
- **Large adaptive layers** use the same stock-aligned steering resolution as
  small ones. Above 64 million cells, the planner first bounds the grid to
  the operation, including arc extrema and the exterior margin. If the
  bounded grid still exceeds that threshold, each front-search tile reads
  enough neighbouring cells to see the entire cutter disk and steering band.
  Uniform cleared heights share storage, and each entry-search tile tracks
  its best candidate. Ties follow the same row and column order as on a
  small layer. The report gives the tiled dimensions and cell size.
  Whole-layer region masks, distance fields and entry connectivity still
  require memory proportional to the bounded footprint. If the estimated
  working set exceeds the available or declared budget, planning refuses
  with `engagement_front steering grid needs about … GiB but only … GiB is
  available`. Split the operation region or provide the required memory.
- **The residual area of a level** (`layers[].clearing`) counts all the
  stock left in the region at that level, from the region and the stock
  (on the steering grid, with the stock's whole-cell bounds), not from
  where the planner could stand. It is what the level's own wall pass left:
  the wall pass marks the skin it cuts cleared as it is queued, like a pass's
  strokes do, so the number is not the deeper hollow the passes before it
  left (#311). A wall pass that is rolled back, skipped or never committed
  marks nothing. `geometric_residual_area_mm2` is the sum
  of `residual_reachable_area_mm2` (within reach of the planner's
  positions: slivers too thin to cut), `residual_unresolved_area_mm2` (the
  cutter reaches it in the region but the planner's positions do not: the
  skin along the walls before the wall pass, a channel tighter than the
  planner resolves) and `residual_unreachable_area_mm2` (beyond the
  cutter's reach: corners, the radial allowance, parts narrower than the
  cutter).
- `cutting_sense`: `"climb"` (default) or `"conventional"` with a clockwise
  spindle.
- **Links and entries** take the options `Roughing`'s adaptive clearing has
  (described with their proofs under
  [3D roughing](#3d-roughing-roughing-restroughing)). All four are unset by
  default. The link options change feeds only: the path is the same, move
  for move. The entry options change how the cutter comes down, never a
  cutting pass.
  - `link_feed_mm_min`: between passes the cutter returns at depth across
    stock it has already cut (a stay-down link). Without this option those
    links run at `feed_mm_min`. With it, each stretch of a link (at most
    2 mm) whose whole cutter footprint the committed stock's cell bounds
    prove clear of stock runs at this feed; a stretch that may touch stock
    (beside a wall's skin, or entering the next pass) keeps `feed_mm_min`.
    There is no default: declare the feed your machine should reposition at.
    On a 50 x 30 x 8 mm pocket (10 mm cutter, 3 mm stepover, 600 mm/min) the
    links are 705 mm against 1,333 mm of cutting; see
    [benchmarks](benchmarks.md) for measured cycle times.
  - `link_chip_thinning` (needs `link_feed_mm_min`): stretches that may touch
    stock lightly feed between the two rates, by radial chip thinning from a
    proven bound.
  - `rapid_descent_clearance_mm`: a level below one already cut is entered
    by a rapid down to this far above the height the committed cuts prove
    clear for the whole tool (and above every stock cell bound under it),
    then the plunge feed. Without it every descent feeds from `feed_z_mm`.
    An entry beside the material it cuts comes down a few stock cells back
    from it and feeds across at depth, which adds a short link.
  - `ramp_clearance_mm`: each helix starts this far above the material it
    meets, never above `feed_z_mm`.
  The wall pass is reached like any other pass (a stay-down link, or a
  descent with these options) and enters on its lead-in arc at `feed_mm_min`.
- `max_stay_down_mm` and `rest_tolerance_mm` do not apply and are refused.
  Corners the cutter cannot reach are left and reported as the level's
  residual area.
- **Arcs in the program (#445).** Each pass's steps are fitted as lines and
  XY arcs within a quarter of a steering cell, and every fitted arc is
  certified like any stroke (inside the region, and within the engagement
  limit against the committed cleared sweeps; an arc that bows out of the
  region between its points is cut as its points' lines instead, counted in
  `refitted_arcs`). The report counts them in `arcs`. On a 50 x 30 x 9 mm
  pocket with a 12 mm cutter at a 0.6 mm stepover, 711 of the 1,128 moves are
  arcs. Post them with `LoweringOptions(native_arcs=True)` on a machine that
  takes G2/G3: they are then about 1,200 to 1,600 blocks. With
  `LoweringOptions()`, or a controller post whose curve policy is linear,
  every arc becomes checked chords within `chord_tolerance_mm`, and the same
  program is about 11,400 blocks.

## Surface mesh inputs

Every operation taking a `SurfaceMesh` (roughing, deburr, flat, parallel,
waterline, steep-and-shallow and the other surface finishing strategies)
requires version 1, millimetres, at least one nondegenerate triangle, and a
finite `surface_error_mm` in **0–0.1 mm, inclusive**. This is the caller's
asserted bound on the mesh's error from the intended surface; 0 means the
facets themselves are authoritative. If the bound exceeds 0.1 mm, supply a
finer mesh with a justified bound; do not reduce the stated error without
improving the mesh. Python checks this range at construction, and the engine
checks it for every mesh input. Preparation errors name the failed check.

## 3D roughing: `Roughing`, `RestRoughing`

Required: `target` (a `SurfaceMesh` of the part, or use
`Roughing.from_solid(...)` with CadQuery), `top_z_mm`, `floor_z_mm`,
`stepdown_mm`, `clearance_z_mm`, `clearing`.

The target follows the [surface mesh input limits](#surface-mesh-inputs),
including the inclusive 0.1 mm `surface_error_mm` maximum.

Direction: `cutting_sense` is `"climb"` (the default) or `"conventional"`
milling with a clockwise spindle along the part's walls, as in Pocket and
Contour. Raster and offset clearing run the part's outline clockwise for
climb (the engine's `clockwise=False`); with `AdaptiveClearing` it is the
clearing's own `cutting_sense`, so state it once. `clockwise` is the engine's
word for the same choice (`True` is conventional): a program that states it
keeps it, and one that states both must agree. Before #618 a program that
stated neither was conventional.

Clears stock in Z layers while staying above the part surface plus
`radial_allowance_mm`/`bottom_allowance_mm`. Each layer protects the part's
projection above it (its "shadow"), simplified within `contour_tolerance_mm`
(default a quarter of the radial allowance; 0 keeps the exact shadow) and
grown by it, so it still contains the exact shadow while its moves no longer
follow every facet of a fine mesh (at most twice that tolerance more stock
is left; the layer report's `shadow.simplified` gives the tolerance and the
exact shadow's vertex count). Because the simplified shadow is bigger, it can
narrow a gap the cutter still fits until no entry reaches it; that layer then
keeps the exact shadow, as it would with `contour_tolerance_mm` 0, and
`shadow.simplified.reason` says so with the entry refusal it avoided. Holes in that projection smaller than a
disk of half the cutter's radius are protected too, since the cutter cannot
enter them (the layer report's `shadow.filled_holes`).

Set `region_first=True` to try roughing two independent enclosed pockets
one at a time with raster or offset clearing. The mode requires persistent
pocket footprints, a separating retained perimeter, and clearance for
the full tool assembly between regions. The exterior runs first, then
each admitted pocket runs through its normal levels. If the geometry or
the existing layer preparation cannot prove that ordering, CAMLib uses
the ordinary depth-by-depth schedule. The optional report field
`region_first_applied` indicates whether the mode was used. Stock, entry,
fixture and posted-program checks apply to both schedules.

A target mesh whose faces were tessellated separately has hairline seams
between neighbouring faces (their shared edge is subdivided differently on
each side). A mesh declares how far the part's surface may be from its facets
(`surface_error_mm`), so two facet edges that should be one may lie up to
twice that error apart, and a gap that narrow says nothing about the part.
Every shadow is therefore closed by the mesh's declared error: gaps, channels
and notches narrower than twice the error are protected, concave corners are
rounded to the error, and nothing is removed (the closed shadow contains the
exact one). Its boundary is then simplified at the scale of eight times
`tolerance_mm`, again only by adding area: shorter edges are absorbed (a seam
leaves the two faces' vertices a hair apart along the outline), and a concave
vertex that stands out by less than that is dropped. The layer report's
`shadow.seam_closing` gives the distance and the area it added. Roughing keeps at least the error clear of the shadow
anyway, so its cutter positions are the same as from the exact shadow. A
seam wider than twice the declared error, and any seam of a mesh declaring an
error of 0 (an exact mesh), still makes the layer's topology ambiguous and is
refused with its location: export the mesh with shared edge vertices
(`camlib.cadquery.export_surface_mesh` does), or declare its real error.
`clearing` is one of:

- `RasterClearing(stepover_mm, routing=None)`: parallel passes;
  `routing="economical"` orders and joins the rows to shorten links,
- `OffsetClearing(stepover_mm, coverage_margin_mm=0.01)`: contour-parallel
  passes, with that much overlap reserved for the coverage proof,
- `AdaptiveClearing(max_radial_engagement_mm)`: engagement-limited clearing
  that follows the boundary between cut and uncut stock
  (`path_strategy="engagement_front"`, the only planner, #190). Passes start from air
  beside the stock or from stock already cleared (proven clear by the
  committed cuts) and helix only into enclosed material; each pass starts at
  the upstream end of the material it cuts; short moves between passes stay
  down when the link is clear.
  - **The engagement is proven, not estimated.** The declared width `w` on a
    cutter of radius `r` is a contact angle, `acos(1 - w/r)`: the arc of the
    cutter in material in a straight pass of that width. Steering runs on a
    fine grid built from the stock model, and then every cutting and
    stay-down link stroke is proven exactly against the committed cleared
    sweeps: its contact angle, not counting the cutter's own trail, is at
    most that limit. The layer report gives `engagement_limit_deg`,
    `proven_max_engagement_deg` (and its width, `proven_max_engagement_mm`),
    `engagement_proved_strokes` and `engagement_replans`: a pass with an
    unproven stroke is planned again 5% narrower.
  - **Confined material is entry motion.** In a pocket barely wider than the
    cutter no step width keeps the contact within the limit, just as the
    helix that opens it cuts a full slot. Strokes still unproven at half the
    declared width are classified by what the wider (180°) query proves: a
    bound past the limit is the confined case — cut as lead moves at the
    entry feed (the helix feed, else the plunge feed) and counted
    (`confined_strokes`, `confined_stroke_mm`, `confined_max_engagement_deg`).
    For a straight stroke whose start pose the preceding motion certified,
    the cutter's own correlated trail proves the whole-stroke
    leading-contact bound is exactly 180° (including the two boundary
    radii); this is an analytic line certificate, not an angular tolerance
    or an endpoint check. Curved strokes still need the ordinary whole-stroke
    query to settle.
    This needs an entry that allows a helix or a ramp; with
    `StockEdgeEntry(helix=None)` the operation stops and names the place. Its
    message says the material *may be* confined, because what it names is a
    stroke the proof could not settle: a proven bound is what shows
    confinement. A stroke whose bound the wider query leaves unresolved is
    never cut and never entered, whatever stopped the query (#309): the
    stroke stays as it was queued, the attempt is rolled back, and the level
    is refused naming both queries' reasons and the proof's counters. Where
    that leaves material a working plan used to cut — corner arcs whose
    certificate does not resolve at default budgets — that is a proof
    limitation, tracked as one: the fix is a proof improvement or an
    independently certified alternative path, not an unproven move.
  - **Each layer ends with a pass along the walls**, where stock still
    stands beside them. The front's passes end at a wall a stepover apart,
    which leaves a cusp between every two pass ends, well over the
    `radial_allowance_mm` asked for (0.16 to 0.30 mm along a straight wall
    where 0.1 mm was asked, with a 6 mm cutter at 0.6 mm engagement). The wall pass runs on the wall's exact offset
    (cutter radius plus the allowance), so the walls are left with the
    allowance and the operation after roughing meets even stock. It runs
    only along stretches where the committed cuts do not already prove the
    cutter's path clear (to within 0.01 mm, or 64 `tolerance_mm` if that is
    more): a wall that ends where the stock does is an open run, and a
    step-up layer beside a vertical wall cuts nothing. Two runs are joined
    through the air between them when feeding across takes no longer than
    a new entry's descent at the plunge feed would
    (`feed_mm_min` x (feed height - layer Z) / `plunge_mm_min`). A run is
    reached like any pass and enters on a quarter-arc lead-in; its strokes
    are proven within the engagement limit like any other, and where one is
    not (an inside corner, where the skin is as thick as the corner is
    deep) it is entry motion as above, or with `StockEdgeEntry(helix=None)`
    the run is left out. Reported per layer as `wall_passes` and
    `wall_passes_skipped`.
  - Every cutting and link move is also checked exactly against the layer
    region before it is emitted, and the run fails rather than emit one that
    does not fit. `omit_empty_cuts` does not apply, the entry
    must be `StockEdgeEntry` or `RampEntry`, and the direction is
    `cutting_sense` (`"climb"` by default, `"conventional"`); `clockwise` does
    not apply.
  - **`entry=RampEntry(angle_deg)`** enters enclosed material by a ramp along
    a straight path instead of a helix (see
    [Ramp entry](#ramp-entry-rampentry)); entries from beside the stock or
    from cleared stock are used first, as with `StockEdgeEntry`. Offset and
    raster clearing refuse a ramp entry.
  - **Areas no entry reaches are listed, not refused** (#250). A roughing
    layer legitimately has material its cutter cannot enter (a rest pass
    with a smaller cutter takes it), so `Roughing` does not follow the
    pocket rule. When a layer starts, each area the cutter fits in that has
    material and no way in (as defined for
    [`AdaptivePocket`](#adaptive-pocket-adaptivepocket)) is put in the
    layer's report, `layers[].clearing.unentered_areas`: `reason`
    (`no_helix_fits`, `no_helix_allowed` or
    `tighter_than_planner_resolves`), `at_mm`, the extent of its tool
    centres (`min_mm`, `max_mm`), `level_z_mm`, `cutter_radius_mm`,
    `radii_tried_mm`, `needed_mm` and `available_mm`. Its stock is in the
    layer's residual area, which counts all the stock left in the layer's
    region (the three parts described for `AdaptivePocket`). A layer whose
    region the cutter fits nowhere in says so in its diagnostics, as a
    pocket plan does, and all its stock is residual. `no_helix_allowed` is
    the entry policy's answer, not the geometry's: an enclosed area whose
    only way in is a helix that `StockEdgeEntry(helix=None)` forbids is
    listed like this and left for a smaller cutter, a ramp or an earlier
    operation, while the layer cuts everything else it can reach (#310). A
    listed area is out of the entry search from then on: its candidate
    centres are dead, so no start is proposed inside it and no helix is
    tried there again — dead is not cleared, and its stock is counted as
    before.
  - **Roughing that would make no motion at all** because of such an area
    is refused, with the first area's place and the options, instead of
    planning nothing. Roughing with nothing left to cut is not an error.
  - Offset and raster clearing fit an entry for every area before any
    motion, with helix radii down to 0.1 mm, and refuse the operation where
    an area has none (for example with `StockEdgeEntry(helix=None)` and an
    enclosed area), naming the area, what was tried and the options. They
    leave no area without an entry, so they list none.
  With `rapid_descent_clearance_mm`
  (opt-in, on `Roughing`), a descent into a column that the committed cuts
  prove clear for the whole tool assembly is rapid down to that far above
  the proven height, and only the rest is fed; otherwise every entry feeds
  down from `feed_z_mm` through material already cut. An entry beside the
  material it cuts (where the whole-cell stock bounds still hold that
  material) then plunges a few stock cells back, where the bounds let the
  rapid come lower, and feeds across at depth. With `travel_clearance_mm`
  (opt-in, on `Roughing`), a rapid between passes leaves the cut straight up
  and travels that far above the highest whole-cell stock upper bound any
  tool-assembly section can meet over the rectangle its two ends span,
  when that is below `retract_z_mm`. The rectangle covers the straight
  route and both axis-first doglegs, since how a controller interpolates
  G0 varies. A clamp declared as an avoid area (the operation's `limits`) is
  crossed above its top by the same clearance whenever that rectangle, grown
  by the widest tool section, meets it; with a containment region the
  rapids are not lowered at all. Fixtures declared only in the run's
  verification scene are not seen by the planner (the run still checks every
  move against them, along the straight route): declare a clamp inside the
  work area as an avoid area, or leave the option off. Beside the stock,
  where no stock bound says anything, the space between two positions the
  cutter is allowed at is taken to be free, as it is for the entries that
  come down beside the stock. A controller may round the corner between two
  consecutive rapids instead of stopping at it (path blending; how far it
  may stray is a setting of the controller, to be read from its manual), and
  a lowered rapid's corners are only this clearance above the stock: give a
  clearance larger than that deviation. Reported per layer as
  `lowered_travels`. A helical entry ramps only
  through material: above the height the committed cuts or the stock cell
  bounds prove clear over its whole bore it descends straight down, and a
  bore that is clear to the layer gets a straight plunge (reported as
  `air_entries`). `ramp_clearance_mm` (opt-in, on `Roughing`) starts each
  helix that far above the material it meets, never above `feed_z_mm`.
  For raster clearing, optional `link_feed_mm_min` applies only to horizontal
  links with an entire tool assembly sweep outside the original stock
  footprint; since the clearing region reaches only 2 × (cutter radius + helix
  radius) past the stock, that takes a holder and shank no wider than that
  band. The guide geometry, entry and cutting feeds, and fixture,
  machine, and posted checks are retained. The report counts promoted
  `exterior_links`. Inside the stock, the same `link_feed_mm_min` feeds a
  horizontal link at depth (a line or XY arc) wherever the committed
  stock's whole-cell upper bounds prove the cutter's footprint along the
  whole link clear of stock (material within 16 tolerances, at most 0.1 mm,
  above the link's depth counts as none, as for engagement-front links); a
  link that may touch stock, or whose proof runs out of work, keeps
  `feed_mm_min`. Reported per layer as `cleared_links` and
  `cleared_link_mm` (#643). For engagement-front clearing,
  `link_feed_mm_min` (opt-in, on `Roughing`) feeds the stay-down links at
  that rate wherever the committed stock's whole-cell upper bounds prove the
  cutter's footprint clear of stock (checked in stretches of at most 2 mm);
  any stretch that may touch stock keeps `feed_mm_min`. Reported per layer as
  `fast_links` and `fast_link_mm`. `link_chip_thinning` (opt-in, needs
  `link_feed_mm_min`) also speeds up stretches that may touch stock lightly:
  a tooth at angle t from the feed direction cuts a chip fz·cos(t) and meets
  material only at lateral offset r·sin(t) from the line, so from the
  smallest lateral offset s of any stock cell the cutter can reach whose
  upper bound is above the link depth (cell extent included), no chip is
  thicker than that of a side cut with ae = r − s. The stretch feeds at
  `feed_mm_min` · f(engagement) / f(r − s), with f(ae) = 2·√(ae/D − (ae/D)²)
  (Sandvik Coromant, radial chip thinning), rounded down to 10 mm/min and
  capped at `link_feed_mm_min`, so no chip is thicker than at `feed_mm_min`
  and the clearing's radial engagement. Reported as `thinned_links` and
  `thinned_link_mm`.

Default entry is `StockEdgeEntry()` (`RampEntry` with `AdaptiveClearing`
only). `retract_z_mm`/`feed_z_mm` work for raster,
offset and engagement_front clearing. `RestRoughing` machines only what earlier operations left
(`rest_tolerance_mm`, 0.01, is ignored), never repeating strokes proven already
cleared. Further options:

- Raster and offset clearing leave out passes whose whole sweep is proven to cut
  only air (reported); `omit_empty_cuts=False` keeps every pass. A pass is
  proven empty when the cutter's plan-view distance from the original stock
  rectangle exceeds its radius (exact for lines and arcs, so a ring rounding a
  stock corner is left out, #612), or when the committed stock under its whole
  sweep is clear. Each layer's clearing region is the stock outside the part's
  shadow, plus a band beside the stock just as deep as a stock-edge entry needs,
  2 × (cutter radius + helix radius) plus the radial allowance (the helix radius
  is the entry's `radius_mm`, or half the cutter radius when left automatic; a
  ramp entry adds none) (#609). The band runs beside a side of the stock only
  along the stretches where the layer's material reaches that side (material
  a wall of the part keeps from the side cannot be reached from beside it),
  grown by the same depth along it. Where the part's wall is the stock's
  own face nothing is beside it to cut, so no pass or link runs round it: a slot
  open at both ends of the stock is entered at its ends, not reached round the
  outside of the block (#612). From a stock-edge entry a layer goes
  straight to its first pass when that is faster, at the entry feed, than
  following its passes at the cutting feed, and the straight link keeps the
  cutter clear of the part as the entry's own link does; otherwise it follows
  its passes (#616). Material thinner than the
  radial allowance (or the tolerance) between the part and the stock's face is
  left for finishing like any other allowance, and a layer with no material
  outside the part has no passes. With independently bounded pockets the region
  stays the grown stock outline. `engagement_front` plans
  its passes from the committed stock and takes no such option
  (`omit_empty_cuts=True` is refused).
- `require_part_at_first_depth=True` refuses a first layer above the top of the
  part (face the stock first).
- `clearing_tolerance_mm` sets the allowed construction error of each layer's
  clearing region; the operation fails if it cannot be kept.
- `stepup_mm` adds step-up layers: after each full `stepdown_mm` layer, layers
  at most `stepup_mm` apart climb back up through that layer's depth, each
  clearing only a band next to the part (the layer's shadow grown by three
  times the cutter radius plus radial allowance, which contains every point
  the full layer could not reach). The stair a full stepdown leaves on sloped
  and stepped walls shrinks to one step-up. Each step-up layer is reported
  with `step_up_of_z_mm`, the full layer it climbs from. Must be positive and
  smaller than `stepdown_mm`. Measured on the roughing test part (2 mm
  stepdowns, a frustum with walls 69 and 76 degrees from the floor): the
  greatest stair on the slopes goes from 2.13 mm to 0.63 mm with
  `stepup_mm=0.5`, for 18% more cycle time with adaptive clearing
  (`roughing-adaptive` against `roughing-adaptive-step-up`). The stair is
  the step-up's whatever the stepdown, so the layers themselves can be deep
  where the cutter and the cut allow it: the same part as one 8 mm adaptive
  layer with the same step-ups keeps the 0.63 mm stair in half the cycle
  time of the 2 mm layers without them (909 s against 1821 s,
  `roughing-adaptive-deep-step-up` against `roughing-adaptive`), with less
  planning time (4.2 s against 7.6 s). Whether a cutter takes its whole
  depth at the adaptive width is the tool's cutting data, which is the
  caller's.

Total roughing depth may exceed the flute length: each deeper layer is
prepared for its actual increment below the preceding layer, with a reserve
for conservative stock bounds. Above the flutes, every emitted move must keep
the declared shank and holder clear of committed stock. A move is admitted
when one of these proves each section above the flutes clear over the whole
move:

- whole-cell stock bounds (nothing in reach stands as high as the section);
- the cutter sweeps already committed. The section's sweep, everything within
  its radius of the move's path, must lie inside the union of the sweeps cut
  at or below the section's bottom, or outside the stock. A straight-shank
  end mill (shank as wide as the cutter) is therefore clear wherever the
  layers above cut: on a path that repeats theirs, exactly, with no margin
  (a line may run along several collinear earlier moves; an arc must be the
  same arc), and anywhere between their passes, as on a drafted or stepped
  wall where each layer's passes lie inside those above. Apart from exact
  repeats, the section is grown by the move's path error and every sweep is
  shrunk by its own (both of the order of the stock sweep's `tolerance_mm`);
  no other allowance is made, and nothing is inferred from samples.

A near-repeat is still refused when it cannot be proven by those certificates
(#228). A deeper pass offset by even one nanometre from an earlier path is
not that path: with a shank as wide as the cutter, its outer edge can extend
past the earlier nominal sweep. An offset smaller than the two paths' combined
error does not supply physical clearance. No tolerance is added to admit it,
and the planner does not silently snap or change the requested path.
Resolving such a job needs a proven path/assembly change, not acceptance of
unproven clearance.

Helical entries on deep layers (#562). A layer's helix is fitted on the
boundary of the region its cutter and helix fit in, so its swept disk
touches the outermost pass, the pass the layers above cut along the walls.
On a layer whose tip is the cutting length or more below the stock top
(within a 16-tolerance guard) the shank has to be proven inside that cut,
and a helix tangent to it leaves the proof no margin. There the helix
centres are taken `64 * tolerance_mm` further in, more than the two paths'
errors (each at most a tolerance and a rounding guard), so the committed
sweeps prove the shank; the proof is unchanged. Shallower layers keep the
tangent fit. A deep-layer entry that truly meets stock above the flutes is
still refused.

The same proof decides the stock sweep's cutting-length check and the
stock-contact verification of the shank, so a move the planner admits is not
flagged afterwards. A move whose shank or holder would enter stock that no
layer above removed is refused with a typed reach refusal naming the layer,
the tool part, the stock it would meet and the tip height. A wider shank or
low holder can therefore still prevent reaching the requested floor. In the
terms of Autodesk Fusion's shaft and holder modes (Fusion help, "Shaft and
Holder Modes reference": separate shaft and holder clearances; "Fail on
collision" aborts the toolpath when the safe distance is violated), this is
fail-on-collision with no added clearance, judged against the stock as the
run has cut it: the tool body may pass exactly where the cutter has been, and
nowhere else.

## Contour: `Contour`

Required: `region` (the part footprint to **keep**), `floor_z_mm`,
`stepdown_mm`, `clearance_z_mm`. Cuts along the outside (`boundaries="outer"`),
inside of holes (`"holes"`) or both (`"all"`). Optional tangent leads
(`lead_in_mm`, `lead_out_mm`) and allowances. It cuts a band one tool wide
next to the wall, not all the stock outside it.

`wall_passes=WallPasses(count, stepover_mm)` (#618) cuts `count` passes along
the wall `stepover_mm` apart (at most the cutter diameter), as established
CAM's "multiple passes". At every depth the outermost pass runs first and the
last pass runs at the radial allowance, where a single pass would. Every pass
is checked like the single pass: the part, `protect`, its leads and its
start. The band cut is widened by `(count - 1) × stepover_mm`.
`unreached_material` is measured on the last pass. Tabs with more than one
pass are refused, because each pass would place its tabs along its own loop
and an outer pass would cut through a tab's bridge. The report gives
`wall_passes`.

Where the cutter cannot follow a loop (#545), a notch, slot or inside
corner narrower than the cutter, the path crosses its mouth and the material
in it stands over every pass. Each such stretch is listed in the report's
`unreached_material` and warned (`CamWarning`): the loop and which boundary
it is, a box holding the stretch, its length and opening, how far the
material reaches beyond the radial allowance (sampled, and a bound: at most
the largest sample plus half the sample spacing, which is the cutter
diameter / 64 or `boundary_tolerance_mm`, whichever is larger), its plan
area as bounds (at least, at most: counted on a grid whose cells each hold
the test with its half diagonal), the Z range, and what to change: a cutter
smaller than the opening less the allowance and margins, in a separate
operation. It is measured on the boundary itself against the path, as
`ThermalCut` measures its kerf (#487). The rounding every inside corner
keeps (the cutter's own radius) is expected and not listed, and a loop the
path follows everywhere lists nothing.

A lead is a straight line tangent to the path where the loop starts (in) or
ends (out). Where the wall curves towards the cutter there (a round bore, a
rounded pocket corner, a notch) a straight lead leaves it at once and would cut
the part: the operation is then refused before any motion, naming the loop and
the lead, where it would cut, and the longest straight lead that fits there (to
the micrometre), or that none does and the lead should be 0.

An arc lead (#510) fits where a straight one cannot:
`lead_in_arc=ArcLead(radius_mm, sweep_deg=90)` (and `lead_out_arc`) puts a
tangent arc of that radius and sweep (more than 0, at most 180 degrees)
between the loop and the straight lead, on the side away from the part; the
straight part (`lead_in_mm` / `lead_out_mm`, 0 for none) is tangent to the
arc's far end. The lead-in runs the straight part, then the arc onto the
wall; the lead-out the arc, then the straight part. Inside a round bore an
arc of a radius smaller than the tool centre's circle lies within it, where a
straight lead leaves it at once. These are the arc leads of established CAM
(Autodesk Fusion, "2D Contour reference", Linking tab: "Horizontal Lead-In
Radius", "Lead-In Sweep Angle" and the "Linear Lead-In Distance" tangent to
the arc). The arcs are cut as arcs (G2/G3 where the machine has arcs) and
checked like the rest of the path; an arc that would cut the part is refused
before any motion, naming the loop and the lead and either the largest radius
of that sweep that fits or, where the arc fits and its straight part does
not, the longest straight part. `Chamfer` takes the same `lead_in_arc` and
`lead_out_arc`. With `compensation="wear"` the controller turns compensation
on with the lead-in's straight part and off with the lead-out's, after its
arc: compensation is started and cancelled only in a straight move (FANUC
alarm PS0034, "NO CIRC ALLOWED IN ST-UP/EXT BLK": start-up or cancel in
G02/G03), so arc leads need both straight parts there.

The offset can start a loop at a corner of the tool path (a pocket corner
exactly the cutter's radius, a notch the cutter bridges), where no lead of
any shape fits. Where the leads at a loop's own start would cut the part,
the loop starts in the middle of one of its edges instead, the longest
first, where both leads are proven clear by the same check (as a machinist
enters a wall mid-edge); the path is the same and the move is reported in
`diagnostics`. Only a loop with no such edge is refused as above.
`cutting_sense` is `"climb"`
(default) or `"conventional"` for a clockwise spindle; `reverse` overrides it
with an explicit loop direction.

`compensation="wear"` posts the same tool-center path with cutter compensation
so the operator can trim size at the machine: `G41` (climb) or `G42`
(conventional) with the tool's D register, turned on over the lead-in and off
(`G40`) before the lead-out. Both leads are required and must be longer than
the largest wear. The D register must hold only the wear (the difference from
the programmed diameter), never the full radius. Declare it per tool with
`ToolSetting(..., diameter_register=...)`; `GCodePost` and the controller
examples write it (GRBL has no cutter compensation and refuses it). By default
every compensated move travels in XY (ramps may also change Z).

For controls that support straight Z travel with compensation active, set
`Contour(..., compensation="wear", clearance_wear_mm=0.02)` to switch on and
off at clearance height on every depth pass. The D register must contain only
the radial correction. Declare the largest absolute correction the machine
will use with `ToolSetting(..., diameter_register=7, max_register_wear_mm=0.02)`.
It may be smaller than the operation's bound. Both tangent leads must be
longer than that bound. The planner checks room for the displaced cutter at
the descent and retract, the tool body against stock, and the enlarged tool
against machining limits. A control must declare how many consecutive axial
blocks it supports under compensation. The supported corner construction
trims inside offsets and limits outside tangent extensions to one register
radius. Scene, limit and posted travel checks allow the resulting corner
excursion of up to √2 times the radial wear. This envelope also applies to
neighboring material declared in `protect`. The posted program is decoded against
that limit and the declared machine travel. The stock preview follows the
programmed contour. The physical wall size depends on the D table and the
controller's corner compensation. A full kinematic machine check still
reports uncertainty under controller compensation (see [Machine crash
checks](machine.md)).

`tabs=Tabs(width_mm, height_mm, count=4)` (or `spacing_mm=...`) leaves holding
tabs on a through-cut part: on passes below the tab top (`floor_z_mm +
height_mm`) the tool rises over each tab, which stays `width_mm` wide on the
part edge. `shape="triangle"` (default) ramps at 45 degrees; `"rectangle"` goes
straight up and over (not allowed with wear compensation). Tabs are spread
evenly along each loop, away from its start; the operation refuses tabs that
do not fit.

`Tabs(..., on_straights=True)` keeps evenly spaced tabs off corners (#28).
Each tab moves the shortest way onto a straight stretch of its loop that holds
the whole tab, its ramps and the tool either side, as CAM systems place tabs
on straight edges (FreeCAD CAM, Tag dressup; Fusion 2D Contour tabs). A tab
moves only inside its own share of the loop (the loop length over the tab
count), so the order, the room between tabs and the room at the loop start
are those the even spacing was checked for. A tab whose share has no straight
stretch with room (a round part, a short edge) stays at its even position and
the report's `diagnostics` name it. Unset, tabs are placed exactly as before.
It cannot be combined with `positions_mm`.

`Tabs(width_mm, height_mm, positions_mm=[(x, y), ...])` puts one tab at each
given point instead, for example to keep tabs off a feature or to hold a part
where it must stay held. This is the "at points" tab positioning of commercial
CAM (Fusion 2D Contour, "Tab Positioning: At points"; the tag positions of the
FreeCAD CAM Tag dressup). Positions are XY points on the part boundary, in the
region's coordinates; arc-length parameters are not accepted, because they
depend on where a loop starts and which way it is cut, and a point does not.

- A point is taken as the nearest point of the boundary when it lies within
  `position_tolerance_mm` (default 0.01) of it. A point farther from every
  selected boundary is refused with its distance; it is never moved further.
  A point within the tolerance of two loops is refused as ambiguous.
- Each loop gets the tabs whose points lie on it. **A loop with no point gets
  no tab**: a hole's slug or a part whose loop has no tab is cut free. The
  operation's report lists every such loop in `diagnostics`.
- The tab is centred where the tool is nearest to the point; a point on a
  convex corner centres the tab on the corner.
- The width, height and shape rules are those of evenly spaced tabs, and so is
  the room a tab needs: tabs whose centres are closer along the tool path than
  the tab width plus the tool diameter (plus both ramps for triangular tabs)
  overlap and are refused, as is a tab that close to the loop start, where the
  tool enters and leaves. Both refusals name the points.
- `positions_mm` cannot be combined with `count` or `spacing_mm`.

`protect=` (a planar region) declares material beside the contour that must
stand but is not contoured (#521): a neighbouring pocket's walls, other
islands, or the part's whole section at the floor. Without it the stock beside
the band is the contour's to cut: contouring an island 4 mm from a pocket wall
with a 6 mm cutter cuts 2 mm into the wall, because in the stock model that
wall is uncut stock like the gap. `protect` is taken to stand over the stock's
whole height, and every path and lead is held off it by the same continuous
protected-part admission as `region`. A contour whose cutter would reach into
it is refused before any move, naming the loop, the point and how deep (the
cutter's radius less the exact distance from its path to the protected
boundary), and the largest cutter diameter that fits every loop; a path the
admission cannot prove clear is refused as such ("cannot prove"), as a
`Chamfer` is beside standing stock (#515). `limits` (avoid areas) remain the
way to lift over areas instead.

`entry=RampEntry(angle_deg)` replaces the plunge at the start of each pass by
one continuous ramp around each loop, from the stock top to the floor (see
[Ramp entry](#ramp-entry-rampentry)), at no more than the angle and no more
than `stepdown_mm` per lap, followed by one lap at the floor. Not combined with
tabs or with limits that block part of a loop (both refused before any
motion).

### A mesh part's outline: `Engine.silhouette_region`

`Contour` takes a planar region. For a part given as a `SurfaceMesh`,
`camlib.Engine().silhouette_region(surface, z_mm, max_error_mm=...)` returns
its **silhouette at a depth** as such a region: the plan-view shadow of
everything at or above `z_mm`. That is the area a flat end mill with its tip
at `z_mm` must stay beside, since the cutter stands over its tip; it is not
the cross-section at `z_mm` (an overhang above the depth is in it).

```python
with camlib.Engine() as engine:
    out = engine.silhouette_region(mesh, z_mm=5, max_error_mm=0.0025)
region = camlib.PlanarRegion.from_dict(out["region"])
wall = camlib.Contour("wall-z5", tool, region, floor_z_mm=5, stepdown_mm=2, clearance_z_mm=15, ...)
```

- At or below the part's lowest point it is the whole part's outline, the
  "silhouette" selection of commercial CAM (Autodesk Fusion: "the boundary of
  the part when viewed from the Z axis of the work coordinate system", also
  for mesh bodies; FreeCAD CAM's Profile of a whole model uses the same
  projected outline). One `Contour` then cuts around the part at every depth.
- Where the outline changes with depth (steps, drafted walls, bosses), make
  one `Contour` per depth, each with that depth's silhouette and floor. A
  silhouette contains the silhouettes of all higher depths, so every pass of
  such a contour, from the stock top down to its floor, stays beside the part.
- To *finish* walls that change with depth, use [`Waterline`](#waterline-finishing-waterline)
  with a flat end mill: its level contours are offsets of the part's shadow
  above each level (the constant-Z "Contour" finishing of commercial CAM).
  `silhouette_region` is for the 2D operations and what only they have: wear
  compensation, tabs, leads, or the outline as a pocket or limit region.

**What it guarantees.** The region is conservative. Facets at or above
`z_mm − surface_error_mm − ` a numerical reserve are projected (the report's
`protected_from_z_mm`), facets seen edge-on (vertical walls) are enclosed
rather than dropped, and the pieces are joined by the exact planar kernel. The
region's `boundary_error_mm` (also in the report) states how far the intended
surface at or above `z_mm` may lie outside the region: the mesh's declared
error, the numerical reserve and the enclosure, about 0.0008 mm more than
`surface_error_mm` at the default `tolerance_mm`. `Contour` adds a region's
error to its clearance and refuses a region whose error its
`boundary_tolerance_mm` cannot hold. Its edges are straight (the mesh's
facets); the outline is as fine as the mesh.

A horizontal face within that reserve of `z_mm` is at the depth, so it is in
the silhouette: for the outline of a boss standing on a face at Z3, ask a
little above the face (`z_mm=3.01` with a 0.001 mm mesh) and cut the face
itself with `Flat` or a pocket.

**Refused:** a silhouette whose error exceeds `max_error_mm` (the message
gives its parts; supply a finer mesh), a depth with nothing at or above it,
an invalid mesh, and a mesh whose facets' projections touch within the
construction tolerance without sharing vertices (not watertight) across a
seam wider than twice its declared `surface_error_mm`, as for `Roughing`.
Narrower seams are closed, as for every shadow (see `Roughing`): channels
narrower than twice the declared error are part of the silhouette and its
concave corners are rounded to the error, which the operations' clearance
(they add the region's `boundary_error_mm`) already covers. `max_error_mm`
has no default.

## Drilling: `Drilling`

For explicitly declared spot and smaller-pilot prerequisites, see
[spot and pilot preparation](drilling-preparation.md). The sequence expands into
ordinary drilling operations and retains every existing release check.

### Optional hole ordering

Given center order is preserved by default. For a pattern with no precedence
inside the operation, opt in with `ordering=HoleOrdering(machine, max_work=...)`
(`HoleOrdering` is exported from `camlib`). The supplied `Machine` must have an
explicit `MotionPolicy`. Its existing dynamics settings, including axis-speed
limits and work-to-machine frame, score nominal exact-stop XY rapid travel.
This does not change the machine's posting or feed-scheduling configuration.

```python
from dataclasses import replace
from camlib import HoleOrdering

# machine and drilling already declare this setup, tools and cutting data.
# machine.motion_policy must explicitly declare acceleration and rapid speed.
drilling = replace(drilling, ordering=HoleOrdering(
    machine, max_work=4 * len(drilling.centers_mm) + 100_000,
))
```

The bounded first-improvement 2-opt search keeps the last supplied center fixed,
so its exit pose and the next operation's entry do not change. It preserves
every center, including duplicates, with no changes to depths, pecks, dwells,
feeds or the selected travel policy. It works with explicit and declared canned
cycles. Operation/tool/pilot dependencies remain the caller's ordered operations;
request ordering only where the centers themselves have no precedence.

The report's `ordering` gives the original-index permutation, `given_seconds`,
`ordered_seconds`, `work`, `max_work` and `work_limit_reached`. The given route
is retained unless the complete candidate scores strictly lower; equal-cost
choices do not move. Work counts model evaluations and route summation. At least
four units per center are required, otherwise preparation refuses before motion.
A search that reaches its budget returns its complete best route and says so;
cancellation refuses without publishing a result. This is a heuristic nominal
time estimate, not a global optimum, controller timing or a clearance proof.
All existing stock, fixture, machine and decoded-output checks still run.

Set `HoleOrdering(machine, max_work=100_000, nearest_neighbor=True)` to try an
additional nearest-neighbour starting route. The existing 2-opt result is fully
scored first and retained unless this complete additional route, improved with
the same 2-opt search, scores strictly lower. Both searches share `max_work`;
the extra seed does not take work away from the baseline. Ties choose the first
unused original index, including coincident hole occurrences; the original
last index stays fixed. The optional `ordering.nearest_neighbor` report gives
`baseline_seconds`, `seed_seconds`, `optimized_seconds` and a `status` of
`selected`, `not_better`, `insufficient_budget` or `not_applicable` (under three
holes). Insufficient remaining work returns the complete baseline with null
seed scores and sets `work_limit_reached`; no partial seed is returned.

This deterministic multi-start heuristic follows Rosenkrantz, Stearns and Lewis,
[An Analysis of Several Heuristics for the Traveling Salesman Problem](https://doi.org/10.1137/0206041)
(1977). It supplies no global-optimality or machine-clearance guarantee.

Reference: G. A. Croes, [A Method for Solving Traveling-Salesman Problems](https://doi.org/10.1287/opre.6.6.791)
(1958); the fixed-endpoint 2-opt slice requested in #23/#29. General pass-order
optimization remains separate work.

### R-plane travel and decreasing pecks

Clearance travel and fixed pecks remain the defaults. `r_plane_travel=True`
returns to `retract_z_mm` between holes. The first approach and final exit
retain the original clearance pose. R stays strictly above the material under
the holes (see [the R plane](#the-r-plane) below). The stream requires both `StreamChecks.scene` and `stock_contact`;
every XY rapid must have **Clear** reports from both before it is committed.
Missing checks, obstruction, exhausted proof budgets and uncertain clearance
refuse the run. There is no automatic clearance-route fallback. Correct the
declaration/budget or explicitly choose clearance travel.

In canned mode, the typed `Cycle.return_to_r` selects `G99`, independently
decoded against the actual moves in both Rust and Python. A dialect must
declare `cycle_return_r` to write it; otherwise its existing explicit-motion
path writes the same moves. The operation cancels the last cycle and lifts
to clearance. G98/G99 changes retain the controller series' initial level
until G80; a new source cycle whose intended initial plane differs starts a
new series. This follows [LinuxCNC 2.9, G98/G99](https://linuxcnc.org/docs/2.9/html/gcode/g-code.html#gcode:g98-g99).

For explicit pecks, use `peck_schedule=PeckSchedule(first_mm, decrement_mm,
minimum_mm, max_pecks=10000)` and omit `peck_mm`. All dimensions are caller
cutting data, not recommendations. The first increment is measured from the
stock top (from the R plane when it is over lower, cleared floors); each later increment decreases to the declared minimum. The last
partial increment stops exactly at the original tip/full-diameter target.
`peck_mode` still selects full retract or chip break, with the existing fed
returns/reentry and declared distances. A budget counts pecks per hole;
exhaustion or cancellation refuses preparation, never truncates the hole.
The minimum must exceed `16*tolerance_mm`. Fixed canned peck preparation also
polls cancellation and refuses schedules beyond the existing covered-event
limit before allocating their queue.

The first/decrement/minimum schedule follows the I/J/K practice documented
by [Haas G83](https://haascnc.com/service/codes-settings.type=gcode.machine=mill.value=G83.html).
It is expanded as explicit motion: requesting `canned_cycle=True` with a
decreasing schedule is refused rather than approximated as fixed Q. Drill
point geometry, target depth, final pose, dwell, feeds and all export gates
are unchanged. The report records the requested schedule and candidate
R-plane link count; those fields confer no clearance or machine authority.
Spot/pilot awareness and automatic tool/material peck recommendations remain
outside this slice.

### Depths and cycles

Required: `centers_mm` (list of (x, y)), `depth_z_mm`, `clearance_z_mm`.
`depth_reference="tip"` (default) means `depth_z_mm` is the tip;
`"full_diameter"` means it is where the drill reaches full diameter. `peck_mm`
enables pecking (`peck_mode="full_retract"` or `"chip_break"`). Drills or
center-cutting flat mills. `retract_feed_mm_min` is the feed out of the hole
where the move is fed. A tip below the stock bottom is refused unless
`allow_breakthrough_mm` allows that much (through holes); the report gives the
breakthrough. Without `canned_cycle` the moves are written as explicit lines.

`dwell_s` pauses at full depth in each hole, as a G82 cycle does: use it for
spot drilling and for counterbores cut with a flat end mill. The dwell is a
separate event after the last cut into the hole, posted as `G4 P<seconds>`
(rounded up to the controller's dwell resolution, never shorter). Posts whose
dialect declares no dwell refuse the program instead of dropping the pause.

`canned_cycle=True` moves exactly as the controller's canned cycle would, so a
post can write one block per hole:

| Settings | Cycle | Motion |
| --- | --- | --- |
| no `peck_mm` | `G81` | feed to depth, rapid out |
| `dwell_s` | `G82` | feed to depth, dwell, rapid out |
| `peck_mm`, `peck_mode="full_retract"` | `G83` | pecks of `peck_mm` from the R plane (`retract_z_mm`), rapid to R after each, rapid back down to `reentry_clearance_mm` above the last peck |
| `peck_mm`, `peck_mode="chip_break"` | `G73` | pecks from R, rapid up `chip_break_lift_mm` after each |

Cycles default to the clearance height (`G98`); `r_plane_travel=True` selects
the checked R-plane mode (`G99`) above. The return amounts are
controller settings (LinuxCNC: 0.254 mm, i.e. 0.010 in), so set
`reentry_clearance_mm`/`chip_break_lift_mm` to the machine's value; the post
refuses a mismatch. Posts without the cycle write the same moves explicitly.
The stock checks prove each rapid inside a hole clear from the plunge that
drilled it. Pecking with a dwell has no standard cycle and is refused.

The control reads Q at its output resolution and pecks Q at a time from R
until Z (FANUC 0i-MB B-63844EN/02 §13.1.6; Haas 96-8210 Rev N, G83/G73;
Centroid CNC12 Milling Operators Manual 12.35/12.29). A `peck_mm` that is not
a whole number of output steps would make the control peck differently from
the plan: 2 mm in inches at 4 decimals is `Q0.0787` (1.99898 mm), and from R22
to Z8 the control then makes eight pecks where 2 mm pecks make seven (#581).
`Job.post` and `Job.post_nc` therefore plan each G83/G73 hole with the nearest
peck the Q word holds that is **not deeper** than `peck_mm` (here 1.99898 mm,
written `Q0.0787`) and report the change in `PostedProgram.adjustments` (and
the run's `adjustments`): operation, field, requested and planned value, and
why. A peck less than one output step is refused. Holes the machine does not
write as a cycle keep their explicit pecks unchanged. A plan posted another way
(a compiled setup's `post`, the Rust posting path) with a peck the Q word cannot
hold is refused by name with the peck to set; so is a hole whose retract plane
and depth, rounded to the output, would change the number of pecks.

### The R plane

`retract_z_mm` is the R plane: where the rapid down from the clearance height
stops and feeding starts (LinuxCNC G-code reference, canned cycles G81-G89,
"Preliminary and In-Between Motion"). It must be
above the material where the drill comes down, and not above `clearance_z_mm`.
Above the stock top it is always accepted. Below the original stock top (holes
on floors already cleared beside a taller rib, say) it is accepted in a run,
where the operation is planned against the stock the earlier operations left:
the remaining stock under every hole's drill footprint (whole cells, so an
overestimate) must be below it. Otherwise the operation is refused with the
hole, the height of the stock there and the fix (raise `retract_z_mm` above it,
or clear that stock first). Stock only loses material, so a top proven before
the first hole holds for every hole. Pecks, the peck schedule and the flute
length are then measured from the R plane, as the canned cycles measure their
pecks; over the stock top they are measured from the stock top, as before.
Planned against the stock box alone (`DrillingPlan::prepare`), R must be above
the stock top.

## Bore milling: `Bore`

Required: `centers_mm`, `diameter_mm`, `floor_z_mm`, `stepdown_mm`,
`clearance_z_mm`. Mills full round holes with a helical path, widening in
`radial_stepover_mm` steps if the hole is much larger than the tool.
`entry_feed_mm_min` (150) is the feed of the helical entry.

`path_strategy` (#30) says how the hole is opened.
- `"rings"` (the default): at each layer a helical turn down at the seed
  radius, a full circle there, then for each wider ring a straight step out
  into the wall and a full circle, and links through the centre to the next
  layer.
- `"spiral"`: one helix down, a turn a layer. The full circle at the seed
  radius is cut only at the floor: on every other layer the next turn removes
  the ramp a turn leaves. Each wider ring is entered on a half circle that
  arrives tangent to the ring, so the width of cut grows from nothing to the
  ring's and no move steps straight into the wall, and the tool goes back to
  the seed radius on a half circle through what the layer has cleared. Every
  cut is an arc; the rings, their radii and the stock removed are the same.
- `finish_allowance_mm` (with `"spiral"`) leaves that much on the wall for one
  finishing circle about the hole's centre, entered and left on tangent half
  circles. It is cut once, at the floor, when the cutter's cutting length
  covers the whole depth, and at every layer otherwise. The circle is a
  single arc, so its roundness is the arc's own accuracy (`tolerance_mm`);
  the report gives `finish_circles`.
- Measured on the benchmark's 12 mm bores with a 4 mm end mill, two rings in
  three layers (`thread-milling`'s bore against `bore-spiral`): feed path 185
  to 158 mm, cycle 19.564 to 16.780 s, and 18.829 s with a 0.2 mm finishing
  circle (`bore-spiral-finish`); two such holes (`holes` against
  `holes-bore-spiral`): 39.176 to 33.608 s. A hole of one ring gains most:
  an 8 mm hole with a 6 mm end mill in four layers, 75 to 50 mm of feed path.
  The worst move meets less material: on a 20 mm hole with a 6 mm end mill
  and a 2 mm stepover, 4.9 mm of width at one stepdown on a straight step
  against 4.1 mm on the half circle that replaces it.

## Reaming and boring: `Reaming`

Required: `centers_mm`, `pilot_diameter_mm`, `depth_z_mm`, `clearance_z_mm`.
The usual G85 cycle: feed from the R plane (`feed_z_mm`) down to
`depth_z_mm`, then `retract_feed_mm_min` back out. The reamer or boring bar is
modeled as a flat cutter of its diameter (not center-cutting); the stock must
show each pilot hole open below the depth first, or the operation stops with an
error.

| Settings | Cycle | At depth |
| --- | --- | --- |
| default | `G85` | feed back out |
| `dwell_s` | `G89` | dwell, feed back out |
| `spindle_stop=True` | `G86` | stop the spindle, rapid out, restart it |
| `fine_bore=FineBore(shift_mm, edge_angle_deg)` | `G76` | (dwell), oriented spindle stop, shift away from the wall, rapid out, shift back, restart |

`canned_cycle=True` runs each hole from the R plane as the controller's
cycle (the R plane is then also the height between holes, so `feed_z_mm` must
equal `retract_z_mm`; it feeds out at `feed_mm_min`), written as one block per
hole where the machine declares it and as explicit moves elsewhere.

`ordering=HoleOrdering(machine, max_work)` (#31) makes the holes in a bounded
shorter order, by the same routing as `Drilling`'s (see its section): from the
machine's declared motion policy, within `max_work`, the last given center kept
last. Every hole is reamed as before and checked as before; only the order and
the travel between holes change. The report's `ordering` gives the order, the
travel time of the given and the chosen order, and whether the work limit was
reached. Unset, the holes are made in the order given.

### Fine boring

`fine_bore` stops the spindle at depth with the bar's cutting edge pointing
along `edge_angle_deg` (work XY, degrees from +X), moves the bar `shift_mm` the
opposite way so the stopped edge clears the finished wall, rapids out to R,
shifts back over the hole and restarts the spindle. Use a
`camlib.tools.BoringBar(id, diameter=, bar_diameter=, reach=, overall_length=)`:
it is modeled as an insert of the bore diameter on a neck of the bar diameter.
`shift_mm` must leave the bar inside the bore: `shift_mm + bar_diameter/2 <=
diameter/2` (less a small guard). The stock-contact check proves every shift
again: the stopped bar is assumed to lie within its bar diameter except the
cutting edge.

The edge direction is a setup premise. The post compares it with the
machine's `oriented_edge_deg` (where the edge points after the oriented stop)
and refuses a mismatch. Machines without a declared oriented stop cannot post
fine boring. The FANUC example writes `G76` (`fine_bore_edge_deg=`); the
Centroid example writes `M19` and explicit moves (`oriented_edge_deg=`).

## Tapping: `Tapping`

Required: `centers_mm`, `pitch_mm`, `depth_z_mm`, `clearance_z_mm`. Rigid
tapping of drilled holes with a `camlib.tools.Tap(id,
drill_diameter=, thread_length=, overall_length=, shank_diameter=)`. Each hole
is tapped from the R plane (`feed_z_mm`, default the retract height) to
`depth_z_mm` and back at the synchronized feed `pitch_mm` × `spindle_rpm`.

- `hand="right"` (default; a thread is right-hand unless designated LH, ISO
  965-1 / ASME B1.1) turns the spindle clockwise (M3) into the hole;
  `hand="left"` turns it counterclockwise (M4). The controller reverses the
  spindle for the return.
- The post writes one controller cycle per hole and its decoder reads it back
  for checking: `G33.1 Z… K<pitch>` with the default dialect (LinuxCNC),
  or `G84 X… Y… Z… R… F…` followed by `G80` on machines that declare
  `tap_cycle` (the Haas example with `rigid_tapping=True`). Machines that
  declare neither refuse tapping.
- Left-hand taps: `G33.1` under `M4` (LinuxCNC reverses whatever direction
  is running), or `G74 X… Y… Z… R… F…` and `G80` on machines that declare
  `tap_cycle_left` (the FANUC 0i-MB example with `rigid_tapping=True`, or
  `rigid_tapping_m29=True`, which writes `M29 S…` before each cycle).
  Machines with neither refuse a left-hand tap. The decoder reads the hand
  back: `G84` needs the spindle clockwise, `G74` counterclockwise, and the
  decoded spindle direction must match the plan.
- Each hole must already be drilled below the tap depth plus
  `bottom_clearance_mm` (default one pitch: synchronized taps such as G33.1
  overrun while the spindle reverses) in the stock. In a run, thread length,
  upper assembly clearance (neck, shank, holder), `feed_z_mm`, and
  `retract_z_mm` are checked against the remaining stock around the holes and
  tool assembly. The R plane must also be above the tap depth so the
  synchronized stroke starts downward.
- The tap is modeled by its drill diameter, so the stock keeps the thread
  flanks (conservative). Feed limits that would change the synchronized feed
  are refused.
- `retract_z_mm` is the height of the rapid travel between holes (default
  the clearance height). Set at the R plane it saves the climb and descent
  at every hole, and is checked like the R plane against the stock between
  the holes and the whole tool assembly. On the benchmark's two holes under
  a 30 mm clearance height (`tapping-clearance-travel` against
  `tapping-r-plane-travel`): rapid travel 100 to 62 mm, cycle 4.444 to
  3.862 s.
- `peck_mm` (#32, unset by default) taps each hole in steps that deep,
  counted from the stock top around the hole, for a deep thread whose chips
  must come out. Every peck is a whole synchronized stroke from the R plane
  and back to it, so the chips leave with the tap; the next stroke re-enters
  the thread already cut and goes one peck deeper, and the last goes to
  `depth_z_mm`. The report gives `peck_mm` and `strokes`.
  - The tap must re-enter its own thread, so the strokes are written only
    for a controller documented to start every synchronized tapping move at
    the same spindle position. LinuxCNC does: "Spindle-synchronized motions
    wait for spindle index, so multiple passes line up"
    ([G-code reference, G33.1 Rigid Tapping](https://linuxcnc.org/docs/html/gcode/g-code.html)).
    The post writes one `G33.1` for each stroke, and the decoder reads each
    back.
  - A machine that taps with a canned cycle (`tap_cycle`, `G84`/`G74`)
    refuses `peck_mm` by name: nothing it declares says a second cycle in
    the same hole starts in phase with the first.
  - It takes longer, as any peck does: 3.533 to 6.813 s on the benchmark's
    two holes with 2 mm pecks (`tapping` against `tapping-peck`).

## Thread milling: `ThreadMilling`

Required: `centers_mm`, `internal`, `diameter_mm`, `start_diameter_mm`,
`pitch_mm`, `top_z_mm`, `bottom_z_mm`, `clearance_z_mm`. Helical thread
milling with a single-profile thread mill (`camlib.tools.ThreadMill(id,
diameter=, tooth_height=, neck_diameter=, neck_length=, overall_length=)`):

- `diameter_mm` is the final diameter of the tooth tip: the major diameter of
  an internal thread, the minor diameter of an external one (for ISO metric
  external threads, major − 1.2269 × pitch). `start_diameter_mm` is the
  drilled hole or the boss.
- One helical turn per pitch between `bottom_z_mm` and `top_z_mm` (tool tip),
  entered and left on tangent semicircles: from the hole center, or from
  outside the boss.
- `right_hand` (default) and `climb` (default) set the direction, as usual
  for a clockwise spindle: climb milling a right-hand thread runs
  counter-clockwise and bottom-up in a hole, clockwise and top-down around a
  boss.
- `radial_passes` splits the thread depth into equal steps; `spring_passes`
  repeat the final pass.
- `radial_schedule="constant_area"` (#33; `"equal"` is the default) takes
  pass k of n to the depth times the square root of k / n instead. A V
  thread's section grows with the square of its depth, so n equal steps
  remove 1, 3, 5, ... parts of it and the last pass is the heaviest;
  constant-area passes each remove the same section, as single-point
  threading's passes do (`TurnThread`). The report's `pass_area_spread` is
  the largest pass's section over the smallest's: 2n - 1 for equal steps, 1
  for constant area. The turns and heights are the same; only the radii of
  the passes before the last change.
- `full_profile=True` (#33) is for a full-profile (multi-tooth) thread mill,
  a `ThreadMill` whose `tooth_height` is the length its teeth cover. Its
  teeth, one pitch apart, cut the whole thread in one helical turn that
  climbs one pitch from `bottom_z_mm`, instead of one turn for every pitch
  of the length. The cutting length must reach from `bottom_z_mm` to
  `top_z_mm`, and the thread must be at least one pitch long; otherwise the
  operation is refused with those numbers. The stock shows the teeth's
  envelope (one cylinder over the cutting length), as it shows a single
  tooth's. On the benchmark's M14 x 1.5 thread, 4.5 mm long in two passes
  (`thread-milling` against `thread-milling-full-profile`): helical turns 6
  to 2, cycle 28.139 to 15.443 s.

Before the tool goes down, the current stock must show the descent column
open down to the start depth (the hole drilled, or the space beside the
boss cleared); otherwise the operation stops with an error. The neck must
clear the thread crests. The stock model shows the swept tooth: below
material that stays above it (the groove), the top height is unchanged.
If the shared undercut-neck check refuses a move, its diagnostic gives the
neck radius, stock cell half-diagonal, path error and conservative clearance
lower bound at the failing cell. A positive cell-centre clearance also gives
the strict square-cell size threshold at that centre. This is a local
resolution hint, not the exact wall clearance or a guarantee for a new grid:
rerun from the original stock at the finer resolution and check every move.
If the current centre has no positive clearance bound, no local cell-size
threshold is given. New stock bounds may still resolve that uncertain cell.
`feed_mm_min` is the feed at the tool center; the cutting edge moves faster
inside a hole (by diameter / (diameter − tool diameter)).

## Trochoidal slot: `TrochoidalSlot`

Required: `start_mm` and `end_mm` (straight), or `path_mm` (along a
centreline; pass `None` for both points), and `width_mm`, `top_z_mm`,
`floor_z_mm`, `stepdown_mm`, `clearance_z_mm`. Slots whose width is more than
the tool diameter and at most twice it, cut with looping low-engagement passes:
orbits at stations along the centreline, joined by links on the centreline's
offset. The first orbit at each depth is a full circle; each later orbit is
D-shaped (a peel loop): its front cuts on the circle, and the back, which
lies inside the disk the previous orbit cleared, returns on a short cut across
the circle with rounded ends. `entry_feed_mm_min` (150) is the entry feed.

```python
# An S-shaped slot: two half turns of radius 7, tangent where they meet.
TrochoidalSlot("s", tool, None, None, 6, 10, 8, 1, 12,
               path_mm=((6, 12, 1), (20, 12, -1), (34, 12, 0)),
               entry=HelicalEntry(3), ...)
```

- Entry: each depth pass plunges at `entry_feed_mm_min` only through air,
  down to the highest stock the first orbit's disk (orbit radius + tool
  radius) can touch, or to the depth the previous pass already cut there.
  Below that it descends on `entry=HelicalEntry(angle_deg)`: whole turns
  around the first orbit's circle, in the slot's sense, no steeper than the
  angle, at the helix's `feed_mm_min` (default `entry_feed_mm_min`), then the
  first orbit at depth. Leave `radius_mm` and `clockwise` unset (the helix
  runs on the orbit circle in the slot's sense). Other entries are refused.
  With no entry declared, a plunge into stock is refused, naming the pass;
  over stock a previous cut already cleared, every pass plunges through air
  and needs none. A plunge to the pass depth counts as through air only where
  no stock cell under the first orbit's disk stands above the pass, or where
  the committed cuts prove the plunging cutter's footprint clear (a cut
  elsewhere in a cell proves nothing; that proof shares one work budget,
  `plunge_proof_work`, across all passes, and `plunge_proof_work_exhausted`
  says when it ran out). A refusal says which applies and how to go on: a
  `HelicalEntry`, a finer stock `cell_size_mm` over stock already cut to the
  pass depth, or fewer, deeper passes. The report counts `helical_entries` and
  `helix_turns`, and `max_air_plunge_mm` is the deepest plunge below the stock
  top.

- `path_mm` vertices are `(x, y, bulge_to_next)`, bulge = tan(sweep / 4) in
  [-1, 1] (at most a half turn per arc, as in `Boundary`); the last bulge is 0.
- The engagement limit holds on curves too: after each orbit, everything left
  lies outside its disk, and the next link and orbit stay within the chord to
  the next station plus the orbit radius, so `max_engagement_deg` bounds the
  exposed edge angle whatever the curvature.
- The step follows the outside of each bend, where the gap between two orbits'
  disks is widest, so the swept width stays within `boundary_tolerance_mm` of
  the slot width.
- Every vertex gets an orbit. At a corner, a link inside that orbit's disk
  joins the two offsets (`corner_links` in the report). Where the slot turns
  away from the link side (an outer corner) the link is an arc of the vertex
  orbit's own circle, in the orbit's sense, tangent to the orbit before it and
  to the link after it (`corner_arcs`). Where it turns toward the link side, a
  tangent link inside that disk would have to circle 360° minus the turn, so
  the link is the straight chord.
- Where the stock along the rest of a piece (a line or an arc) is already
  clear, one link covers it (`stock_clear_advances`); the next orbit is then a
  full circle.
- Over stock an earlier operation in the setup has cut (any committed cut, not
  only one on this slot's path), each advance is measured against that stock
  instead of taking the closed-form step, so where an earlier cut left less to
  remove the advance can be longer within the same limit. The planner
  tries the longest advance the wall coverage allows (`boundary_tolerance_mm`),
  then half way to it, and keeps the first whose link and the full circle at
  the new station are both proven within `max_engagement_deg` against every
  committed cut (an upper bound, not a sample). Otherwise the advance is the
  closed-form step, as on fresh stock. A slot whose every piece is limited by
  coverage, not engagement, or is shorter than one step has no longer advance
  to try and does not read the earlier cuts. On fresh stock nothing changes. One work budget across the
  slot bounds the proofs (`step_proof_work`; `step_proof_work_exhausted` says
  when it ran out and the remaining advances took the closed-form step). The
  report counts the measured advances (`measured_steps`) and the length they
  added (`measured_extra_mm`); `max_bounded_engagement_deg` includes their
  proven angles.
- Links run on the left of the centreline for `clockwise=True`, on the right
  otherwise. An arc bending toward that side needs a radius above the orbit
  radius (width/2 − tool radius), otherwise the slot is refused, naming the
  radius. Reverse `clockwise`, or use a narrower slot or a larger tool.
- The return: when the orbit at the previous station at the same depth
  cleared a disk of radius orbit radius + tool radius, a cutter centre far
  enough inside that disk (by the guard) keeps the whole cutter inside it. The
  back arc's two ends are such centres; the arc it replaces is shrunk by the
  planning tolerance. The return is three moves: an arc of radius 0.1 × orbit
  radius tangent to the orbit at the first end, a straight line parallel to
  the chord, and a matching arc tangent to the orbit at the second end, so the
  path is tangent throughout and the machine need not stop at either end. All
  three lie between the chord and the arc they replace, inside the disk of
  allowed centres, so the return cuts nothing. A back arc too short for the
  fillets (under 64 guards long) stays an arc. The orbit's cut front, its engagement bound and the swept width
  are those of the full circle. No return follows a seed orbit or a
  stock-clear advance (no adjacent previous orbit). The report counts the
  returns and the path they saved against the arc (`return_chords`,
  `return_chord_saved_mm`).
- `air_feed_mm_min` feeds the returns. It must be finite and at least
  `feed_mm_min`. These moves retain `air` intent through
  posting and independent decoding. Both native and posted stock replay must
  prove their whole cutter sweep inside committed clearance; unresolved
  clearance or rounding into fresh stock refuses the run. Increase output
  precision or disable the optional air feed to resolve a posting refusal.
  The report counts air-fed arcs in `air_fed_arcs`. The total air-fed
  distance in `air_fed_mm` includes both arcs and straight returns. Without it, the returns are cut moves at
  `feed_mm_min`.

### Finishing the walls

The orbits leave the walls scalloped within `boundary_tolerance_mm`. For a
finished wall, cut the slot narrower than drawn by an allowance on each side,
then take the allowance off both walls with a `Contour` on the slot's outline,
a hole in the part's footprint (`boundaries="holes"`). On straight walls the nominal
radial engagement angle is `acos(1 - allowance / tool_radius)` (26 degrees for 0.2 mm with a
4 mm tool). The actual engagement varies with the scallops and around the
rounded ends. The contour uses a declared ramp entry:

```python
# The drawn slot from (x0, y) to (x1, y), width w: its centreline offset by
# w/2 on both sides, with half-circle ends (bulge 1).
outline = Boundary(((x0, y - w / 2, 0), (x1, y - w / 2, 1), (x1, y + w / 2, 0), (x0, y + w / 2, 1)))
plate = PlanarRegion("plate", (Component(plate_outline, (outline,)),))
# cutting holds feed_mm_min, spindle_rpm, tool_number, length_register and coolant.
slot = TrochoidalSlot("slot", tool, (x0, y), (x1, y), w - 2 * allowance, top, floor,
                      stepdown, clearance, entry=HelicalEntry(3), entry_feed_mm_min=entry_feed, **cutting)
walls = Contour("walls", tool, plate, floor, stepdown, clearance, boundaries="holes",
                entry=RampEntry(3), plunge_mm_min=plunge_feed, **cutting)
```

`python/tests/test_slot.py` (`TrochoidalSlotWallFinishTest`) checks this on a
fine stock grid at both straight walls and both rounded ends. It also checks
the removed-volume bounds against the volume of the drawn slot.

## V-carve: `VCarve`

Required: `region` (letters or a logo as a `PlanarRegion`), `top_z_mm`,
`clearance_z_mm`, and a V bit (`ChamferMill`). For each point of the outline
the bit goes to the largest disk inside the region that touches it, as deep as
its cone must be to be that wide at `top_z_mm`, so the walls are sharp: convex
corners run out to the surface, concave corners are swept around. Every
interior point lies in one of those disks, so the region is cleared; between
outline samples (`sample_mm`, 0.05) the carve is checked against the outline
and refined where it would cross it. Samples that lie on one straight line
in space (along a straight wall, a channel of even width, a corner's
bisector) are joined into one move, each sample left out within the planning
tolerance of it and its cone still fitting the region there (#37: an
L-shaped letter went from 1,986 moves to 639, a rectangle's border from
2,007 to 22; the report counts `joined_samples`). Parts narrower than a flat-tipped bit's
tip are left (reported). `max_depth_mm` limits the depth; a region too wide
for it is refused, since its middle needs a flat clearing tool.

Flat-bottom V-carving (#37) is that clearing tool and the carve together,
for large letters and logos. `flat_bottom=True` (with `max_depth_mm`) carves
a wide region's border at the depth limit, the bit's centre the cone's
radius there inside the outline so that the cone is on the outline at the
top surface; corners and narrow parts are carved as deep as they are wide,
as before. `camlib.v_carve_flat_bottom(id, v_bit, flat_tool, region,
top_z_mm, clearance_z_mm, max_depth_mm=, stepdown_mm=, stepover_mm=, ...)`
returns the two operations to add to a setup: a `Pocket` with the flat tool
that clears the middle to `top_z_mm - max_depth_mm`, its walls left the
cone's radius inside the outline (where the cone meets the floor), and the
`VCarve`. Settings for one of them go in `pocket=` and `carve=` (tool and
length numbers); the rest go to both. The report gives `flat_offset_mm`
(that radius) and `flat_border_mm` (the carve's length at the limit). The
end mill leaves the floor's inside corners at its own radius, which the
material check reports; a smaller end mill leaves less. Measured on a
30 x 20 mm rectangle with a 90 degree bit, 2 mm deep: the cone is within
0.002 mm of the outline at every point of the carve, and the stock
afterwards is as deep as each point is far from the outline, 2 mm at most,
to the stock model's 0.1 mm cells.

## Trace / engrave: `Trace`

Required: `paths`, `top_z_mm`, `depth_z_mm`, `stepdown_mm`, `clearance_z_mm`.
The tool center follows each path with no radius offset (text and logo
engraving with a chamfer tool, edge breaks, slots along a path), or runs
beside it with `side_offset` (below). Depth passes
run from `top_z_mm` (at most the stock top) to the tool tip at `depth_z_mm`.

```python
from camlib import Trace, TracePath, TraceLine, TraceArc

path = TracePath((4, 4), (TraceLine((14, 4)), TraceArc((14, 7), 180)))
op = Trace("engrave", tool, (path,), top_z_mm=6, depth_z_mm=5.5,
           stepdown_mm=0.5, clearance_z_mm=8, feed_mm_min=400, plunge_mm_min=100,
           spindle_rpm=18000, coolant="off", tool_number=3, length_register=3)
```

A `TraceArc(center, sweep_deg)` is given by its center and sweep in degrees
(positive is counter-clockwise), so its end point and radius are always consistent. A path
is closed when its last segment ends on its start. Arcs stay native G2/G3
where the controller and precision allow. Nothing protects the part except the
configured checks, since the path is the programmer's. Supports
`retract_z_mm`/`feed_z_mm`.

### Ramp down around closed paths: `entry=RampEntry(angle_deg)`

By default every depth pass plunges straight down at the path's start, which
leaves a mark there at each level and takes a retract and a rapid between
passes. With `entry=RampEntry(angle_deg)` each closed path is cut in one
continuous descent around itself instead, from `top_z_mm` to `depth_z_mm`: no
lap steeper than the angle and none deeper than `stepdown_mm`, at the entry's
feed (default `plunge_mm_min`), then one flat lap at the depth that cuts the
sloped floor away. This is the ramp `Contour` uses on its loops (FreeCAD
CAM's helix ramp on a closed path: whole laps, bound by the angle and by a
pitch per turn). The angle has no default: declare what the tool and material
take.

Every path must be closed. An open path is refused by name (it has no lap to
descend around): trace open paths in their own `Trace` without the entry. A
helical or stock-edge entry is refused, as is a ramp together with limits that
block part of a path.

### Cutter on one side of an open path: `side_offset`

`side_offset=TraceSideOffset(side, radial_allowance_mm=0)` keeps a flat end
mill beside each path instead of on it: the tool centre runs at the cutter
radius plus the allowance to the `"left"` or `"right"` of the direction of
travel. This is a contour along an open chain of edges (an open edge, a step),
which `Contour` cannot take because it needs a closed region. It is the
sideways compensation of commercial CAM: Autodesk Fusion's Trace offsets "to
the left and right of the selected contours" as its 2D Contour does ("Trace
milling strategy" and "Side Compensation with Trace reference" in the Fusion
help), and FreeCAD CAM's Profile cuts beside open edges, stopping at their
ends.

```python
from camlib import Trace, TracePath, TraceLine, TraceArc, TraceSideOffset

edge = TracePath((6, 10), (TraceLine((20, 10)), TraceLine((20, 18)), TraceArc((24, 18), -90)))
op = Trace("step", tool, (edge,), top_z_mm=10, depth_z_mm=8.5,
           stepdown_mm=0.5, clearance_z_mm=12, feed_mm_min=400, plunge_mm_min=100,
           spindle_rpm=12000, coolant="off", tool_number=1, length_register=1,
           side_offset=TraceSideOffset("left", radial_allowance_mm=0.2))
```

- The offset path is exact: lines move parallel, arcs keep their centre, a
  joint that turns away from the cutter is rounded by an arc about it (the
  cutter rolls around the corner, staying in contact), and a joint that turns
  towards the cutter is trimmed where the neighbouring offsets meet. Arcs stay
  arcs.
- The path starts and ends on the normals through the path's two ends: the
  cutter does not wrap around them. Extend the path if the cut should run past
  an end.
- With a clockwise spindle (M3), `"left"` is climb milling and `"right"`
  conventional, as with G41 and G42.
- Refused, with the path and segment named, rather than cut differently: an
  arc curving towards the cutter that is not larger than the offset; a segment
  the cutter cannot reach at this offset (a notch or corner tighter than the
  cutter); a path that folds back on itself or passes closer to itself than
  the offset; a closed path (use `Contour`); a cutter that is not a flat end
  mill; a negative allowance. Use a smaller tool or allowance, or split the
  path.
- The run's report gives `side` and `side_offset_mm` (radius plus allowance).
  Without `side_offset` the operation and its serialisation are unchanged.
- Controller wear compensation (G41/G42) is not available on Trace; `Contour`
  has it for closed profiles.

## Perfect Mondrian partition panel: `mondrian_trace`, `mondrian_mark`

A pattern, not a machining strategy: a square panel divided into 42
rectangles that all have the same area, no two of them the same shape. The
lines are engraved with [`Trace`](#trace--engrave-trace) (`mondrian_trace`) or
marked on sheet with [`ThermalMark`](#plasma-and-laser-marking-thermalmark)
(`mondrian_mark`).

**Source and proof.** A Mondrian partition cuts a square into rectangles with
whole-number sides, no two congruent. It is *perfect* when the rectangles also
have equal area. The partition used here is the one written out and proven in
<https://github.com/skyho0526/perfect-mondrian-partition> (Apache-2.0,
`PerfectMondrian/Final.lean`, `exampleRects`, commit
`17e4caa35884f07043b6e4f767c47334f754e091`): a machine-checked proof that the square of
side 1,366,041,600 is cut into 42 such rectangles, each of area
44,430,229,831,680,000. camlib copies that table of whole numbers
(`camlib.mondrian.RECTANGLES`; notice in
[THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md)) and its tests check it
again in exact integers: 42 rectangles inside the square, equal areas that add
up to the square's, no overlap, the square covered, all shapes different.

**What it does not give.** The source proves that this one partition exists.
It is not a cutting optimisation and says nothing about path length, cycle
time, finish, tool load or material use. camlib claims no machining benefit
from it. The toolpaths are ordinary `Trace` and `ThermalMark` runs with their
usual checks.

```python
import camlib

# Engrave a 200 mm panel 0.3 mm deep with a V bit, lower-left corner at (10, 10).
op = camlib.mondrian_trace("panel", vbit, (10, 10), 200, top_z_mm=6, depth_z_mm=5.7,
                           stepdown_mm=0.5, clearance_z_mm=10, feed_mm_min=600, plunge_mm_min=150,
                           spindle_rpm=18000, coolant="off", tool_number=3, length_register=3)

# Mark the same panel on a plate before it is cut out.
mark = camlib.mondrian_mark("panel", torch, parts, (10, 10), 200, feed_mm_min=4000,
                            mark_height_mm=2.5, power_percent=100, mark_width_mm=0.8,
                            tool_number=1, length_register=1)
```

| Function | Returns |
| --- | --- |
| `perfect_mondrian_rectangles(origin_mm, side_mm)` | The 42 rectangles as `(x0, y0, x1, y1)` in mm, in the source's order |
| `perfect_mondrian_paths(origin_mm, side_mm, border=True)` | The lines as `TracePath`s |
| `mondrian_trace(id, tool, origin_mm, side_mm, top_z_mm, depth_z_mm, stepdown_mm, clearance_z_mm, border=True, ...)` | A `Trace` over those paths |
| `mondrian_mark(id, tool, parts, origin_mm, side_mm, feed_mm_min, mark_height_mm, border=True, ...)` | A `ThermalMark` over those paths |

| Parameter | Meaning |
| --- | --- |
| `origin_mm` | The square's lower-left corner (x, y) in the setup's frame |
| `side_mm` | The square's side. The pattern only scales: at 100 mm the narrowest rectangle is 2.49 mm wide and the widest is 95.5 mm long |
| `border` | `True` (default) also traces the square's outline. `False` traces the 41 inner lines only, for a panel whose edge is cut or already there |
| everything else | Passed to `Trace` or `ThermalMark` unchanged. Feeds, speeds, heights, power, mark width and tool numbers have no default here either |

- **Each line once.** Edges shared by neighbouring rectangles, and edges that
  continue each other in a straight line, are merged into whole straight
  lines in exact integer arithmetic before anything is scaled. No stretch is
  traced twice and no straight line is cut in pieces. In all there are 22.53
  sides of line: the outline (4 sides) and 41 inner lines (18.53 sides).
- **Exact joints.** Each coordinate is one of the source's whole numbers
  scaled by one division, so the same line has the same coordinate wherever it
  is used, and lines meet exactly.
- **Order.** The outline comes first as one closed path, counter-clockwise
  from `origin_mm`. The inner lines follow as one open path each, starting
  from `origin_mm` and always taking the line with the nearest end next. The
  order is the same on every run and keeps travel short (2.95 sides of rapid
  travel between the inner lines); it is not claimed to be the shortest.
- **Engraving.** The tool centre runs on the lines, so the groove's width is
  the tool's. Choose the tool and depth for the narrowest rectangle at your
  size. The inner lines are open paths, so `entry=RampEntry(...)` is refused
  as for any open path.
- **Marking.** `ThermalMark` proves every mark's width inside one part, and
  the inner lines run out to the square's sides. Keep the square inside the
  part by at least half the mark width plus `edge_clearance_mm`, with or
  without the border; a square on the part's own outline is refused. Cut the
  part out afterwards with `ThermalCut`.
- **Refused** with a `ValueError` naming the argument and its value: an
  `origin_mm` that is not two finite numbers, a `side_mm` that is not a finite
  number above 0 or is too small for the lines to stay apart at that origin,
  a `border` that is not `True` or `False`.
- A relief panel (each rectangle pocketed to its own depth) is not provided:
  a cutter confined to each rectangle leaves material standing in every
  corner, so it needs more than one `Pocket` per rectangle to be right.

## Undercut: `Undercut`

Required: `paths`, `tip_z_mm`, `entry_mm`, `clearance_z_mm`; optional
`exit_mm`. An undercut cutter (`TSlotCutter`, `KeyseatCutter`,
`LollipopCutter`, `DovetailCutter`) follows tool-centre paths (`TracePath`) at
one tip height, under material left by earlier operations: the wide bottom of
a T-slot under a slot milled first, a keyseat in a wall, a dovetail on a slot
or pocket wall. As established practice (Machinery's Handbook, milling
cutters; cutter makers' application guides), the cutter goes down to depth
in open space (`entry_mm`: outside the part, or a cleared pocket), cuts
sideways and goes back up in open space (`exit_mm`, or back along each open
path to its start and the entry). It never plunges into material.

```python
from camlib import TracePath, TraceLine, TSlotCutter, Undercut, DexelStockSpec

cutter = TSlotCutter("tslot", diameter=10, width=2, neck_diameter=3,
                     neck_length=10, overall_length=50, shank_diameter=6)
op = Undercut("t-slot", tool, (TracePath((-8, 10), (TraceLine((38, 10)),)),),
              tip_z_mm=3, entry_mm=(-8, 10), exit_mm=(38, 10), clearance_z_mm=20,
              feed_mm_min=300, plunge_mm_min=100, spindle_rpm=6000,
              coolant="flood", tool_number=2, length_register=2)
```

Undercut operations, and lollipop and dovetail cutters in any operation,
need tri-dexel stock (`DexelStockSpec`); a height-field setup refuses them.
The plan proves, on the run's height view, that the columns where the tool
goes down and up are open for the whole assembly, and refuses otherwise. The
tri-dexel sweep refuses a move whose neck, shank or holder may touch
material (a neck wider than the slot above). Compare the result with the
part with `DexelStockState.compare_solid` (a closed mesh of the part); the
stream's material stages compare the height view, which cannot hold an
undercut.

## Chamfer: `Chamfer`

Required: `region`, `top_z_mm`, `width_mm`, `clearance_z_mm`. Chamfers the
top edges of a region with a chamfer mill (`ChamferMill`). The depth comes from
the tool's angle and tip. `boundaries` selects outer edges, holes or both.
`cutting_sense` is `"climb"` (default) or `"conventional"`; `reverse` overrides
it. Wider chamfers are cut in steps of `width_step_mm` (default: one pass).
`tip_clearance_mm` (0.5) cuts the chamfer's lower edge that far out along the
cone from the tool's tip (radially), so the flank cuts, not the point. `lead_in_mm`/`lead_out_mm` add tangent
leads. A tool that does not cut at its center needs its entry proven cleared
in the stock first.

The tip must be within the flutes' reach of the stock top. In a run, planned
against the stock the earlier operations left, a chamfer on an edge of a lower
floor already cleared (deeper below the original stock top than the flutes
reach, though the cutter meets only the stock at that floor) is instead checked
move by move, as `Parallel` and `Waterline` are (#161): the parts above the
flutes (neck, shank, holder) must stay above the committed stock within their
reach, or the move is refused naming the part, the stock's top and the tip.

Before a streamed chamfer starts, the planner checks the cone along the
entire loop and its leads against remaining stock above `top_z_mm`. A wall
or boss can meet the wide end of the cone even when the tip clears the edge.
If the stock proves contact, the refusal names the loop, location and depth.
If the stock bounds allow contact but cannot establish its depth, the refusal
names the location and possible depth. Clear the obstruction or use a smaller
cone. Finer stock bounds can resolve an uncertain result.
Standalone planning with only a `StockSpec` cannot check a previously cut
wall or boss. Use a streamed setup to check the remaining stock.

**Inside corners (#35).** The tool axis runs on the boundary's offset. Round
a convex corner of the part that is an arc, and the chamfer is whole. Inside a
corner of the part the axis turns on the spot and the cone cannot follow the
walls in, so the chamfer's top edge there is rounder than the walls' edges
meeting. The report lists every such corner in `inside_corners`: the `loop`,
`at_mm` (where the axis turns), `angle_deg` (the angle of the corner) and
`unreached_mm`, and gives the greatest as `max_unreached_corner_mm` (0 for a
part without inside corners).
- `unreached_mm` is how far the edge the straight walls get lies beyond the
  cone in the corner: the farthest point of that edge from the axis' corner,
  less the cone's radius at the chamfer's top. It is computed exactly from
  the boundary's lines and arcs, not from the stock.
- For two straight walls meeting at `angle_deg` it is the axis offset
  (`applied_axis_offset_mm`) times (1 / sin(angle / 2) − 1): 0.31 mm in a
  square corner with a 0.5 mm tip flat and the default 0.5 mm tip clearance.
  A smaller `tip_clearance_mm` or a sharper tip brings the axis nearer the
  wall and the amount down in proportion.
- An inside corner filleted with a radius the axis offset fits inside is not a
  corner of the path and leaves nothing; a smaller fillet leaves its share
  ((offset − radius) times the same factor for straight walls).

`feed_z_mm` (the height where the rapid descent ends and the plunge feed
begins; default the clearance height) matters most on a short operation like
a chamfer. On the benchmark's annulus (`chamfer` against
`chamfer-feed-height`, 0.5 mm above the stock): the chamfer's cycle goes
from 11.197 to 10.217 s with the same material removed.

## Deburr: `Deburr`

Required: `surface` (the finished part as a `SurfaceMesh`), `levels`, the
break size, `clearance_z_mm`, and a chamfer mill (`ChamferMill`), ball-end
mill (`BallEndMill`) or bull-nose mill (`BullEndMill`). Breaks the horizontal
edges of a finished part (every boundary of every upward-facing planar face)
and, given the part's convex `edges`, sloped edges with a ball-end mill,
accounting for every convex edge.
`camlib.cadquery.deburr_levels(solid)` makes the levels (the faces at each
height, exported exactly):

```python
from camlib import Deburr
from camlib.cadquery import deburr_levels, export_surface_mesh

op = Deburr("deburr", c90, export_surface_mesh(part), deburr_levels(part), 0.5, 30,
            feed_mm_min=600, plunge_mm_min=200, spindle_rpm=10000,
            tool_number=2, length_register=2, coolant="flood")
```

- The tool axis runs on the outward offset of each face boundary, so the
  break is the tool's own profile seen across the edge, whatever the edge's
  curvature. A face point s inside the boundary is at least the offset plus
  s from the path (exactly that on a convex stretch).
- **Chamfer mill:** the cone breaks the edge `width_mm` wide on the face and
  the chamfer depth down a vertical wall (`wall_depth_mm` in the report:
  equal for 90 degrees). The axis is `tip_clearance_mm` (0.5) beyond the
  tip's flat, which keeps the point out of the cut.
- **Ball-end or bull-nose mill:** the break is a concave arc of the tool's
  corner radius rc (`break_profile` "arc"). Across the edge, the corner's
  circle has its centre c outward of the wall and c above the face, on the
  edge's outward bisector. The tool tip is then rc - c below the face and
  the axis r - rc + c outward of the boundary (r the tool radius). Because
  c >= 0, only the corner arc reaches the part: the flat bottom stays
  outside the wall and the body above the corner stays above the face. Give
  the size in one of two ways:
  - `width_mm` L, the leg: equal legs L on the face and down a vertical
    wall, c = (sqrt(2 rc^2 - L^2) - L) / 2. L is at most rc.
  - `break_radius_mm` rho (with `width_mm=None`): the largest break that
    stays inside a fillet of radius rho. The corner circle touches the
    fillet's circle, c = rc / sqrt(2) - rho (1 - 1 / sqrt(2)), and rho is at
    most rc (1 + sqrt(2)). The legs are then L = sqrt(rc^2 - c^2) - c, less
    than rho.

  The report gives the legs (`face_width_mm`, `wall_depth_mm`), the axis
  offset (`axis_offset_mm`) and `fillet_radius_mm`: the smallest fillet
  radius whose fillet contains the break. Checking the stock against the
  part filleted with that radius shows no gouge. The break's lower edge
  must be at least `tip_clearance_mm` out from the end of the tool's flat
  (c >= `tip_clearance_mm`, the ball's centre line for a ball), so the
  point does not cut. A larger break is refused.
- **Drafted walls** (chamfer mill): a planar wall hanging off the boundary
  at draft beta below alpha, the cone's half angle, is found in the part
  mesh. Each of its points is depth tan(beta) out from the boundary. The
  cone ends the break on it at depth h = width / (tan alpha - tan beta),
  the slant leg h / cos beta. The level's axis moves out by h tan(beta) for
  the steepest such wall, so the break's lower edge there keeps the tip
  clearance and the width on the face stays exact (`level_details`:
  `axis_offset_mm`, `tip_z_mm`, `max_wall_draft_deg`). The proof excludes
  such a wall only down to that depth. The cone reaches a point at depth d
  only if d (tan alpha - tan beta) < width (plus the proof's margins), so
  nothing deeper is cut. A wall drafted too steeply for the cone, at or near
  its half angle or beyond its radius, stays an obstacle, and the stretch is
  reported with that reason. With a ball-end or bull-nose mill, drafted
  walls stay obstacles and are reported (use a chamfer mill).
- **Fillets:** `deburr_levels` lists the boundary edges where a face meets
  a fillet tangentially (`DeburrLevel.broken_edges`, from OpenCascade's
  `BRepOffset_Analyse`). There is no sharp edge there, so the stretch is
  reported as already broken (`already_broken_length_mm`), not unreachable.
- Nothing else is touched, by an exact proof for the whole tool (cone or
  corner arc, neck, shank and holder) against the part above the face,
  below the break and anything in the break's height band that is not the
  face, a vertical wall under its boundary or (to the depth above) a drafted
  wall hanging off it. The arc's contact is a
  concave maximisation like the cone's. It is bounded without a slope
  bound, because a full quarter arc is vertical at its rim, and tested
  against dense sampling. The proof allows for the mesh's `surface_error_mm`
  and two stock cell diagonals.
- A stretch that cannot be proven is not cut. The tool retracts and
  re-enters where cutting can be proven again (entries and exits are proven
  too). Each stretch is reported in `skipped`: concave stretches, where a
  wall rises from the face, in `concave_length_mm` (nothing to break); convex
  edges the tool cannot reach in `unreachable_length_mm`.
- The stock must already be machined to the part. A non-center-cutting
  tool enters only where the stock is proven clear under its tip.
- **Every convex edge** (`edges`, from `camlib.cadquery.deburr_edges`, which
  lists each convex edge as horizontal, vertical or sloped with its faces'
  normals; convexity from OpenCascade's `BRepOffset_Analyse`): the report's
  `edges` accounts for each one as `cut`, `partly cut` or `skipped`, with
  the reasons for what was not cut. A horizontal edge on a level's boundary
  takes the level's result.
- **Sloped edges** (and horizontal edges under a sloped face), when straight
  between planar faces, are broken with a ball-end mill. The ball's centre
  runs on the edge moved s out along the outward bisector b of the faces'
  normals (cos g = b . n), which leaves a cylindrical cove with equal legs
  L = sqrt(R^2 - s^2 cos^2 g) - s sin g along both faces, whatever the
  slope. `width_mm` gives L; `break_radius_mm` rho gives s = R + rho -
  rho / cos g, the cove touching a rho fillet. For a 90 degree edge these
  are the horizontal formulas. The proof is against the part with the two
  faces' strips along the edge replaced by the cove itself (radius R plus
  the proof's margins), so the whole assembly may touch nothing else. That
  matters for the shank on a steep edge. Near the edge's ends, where the
  ball would reach the next face, the path stays unproven and is reported.
- Skipped with a reason: vertical edges (breaking one needs the tool's side
  run along it), edges with a face facing down (they need a tilted tool,
  #5/#6), curved edges that are not on a level, and edges off the levels
  with a chamfer or bull-nose mill.

## Parallel finishing: `Parallel`

Required: `surface` (`SurfaceMesh`), `floor_z_mm`, `stepover_mm`,
`clearance_z_mm`. Ball end mill raster along `axis` following the surface.
`path_error_mm` (0.005) bounds how far the path may deviate between computed
points; `safety_margin_mm` (0.005) keeps the tool that far above the exact
no-gouge height; `stock_to_leave_mm` leaves material. In a direct comparison
with OpenCamLib's drop-cutter on the same mesh, camlib's tip stayed between
+0.0046 and +0.0099 mm above the exact no-gouge height.

`floor_z_mm` is the lowest Z the finish follows: facets below it are clipped
there, and a flat plane at that height stands for everything below. It may be
the height of a flat face of the part (a dome's base, a pocket's floor).
Tessellators put the vertices of such a face a rounding either side of its
height; where a facet's vertex lies just below the floor, clipping gives two
points on the floor a rounding apart. Those points (both on the floor, at
most `tolerance_mm` apart) are merged, and their distance is added to the
mesh's `surface_error_mm`, which every offset from the surface includes and
the report gives. A clipped piece that would still be below the
`tolerance_mm` resolution is refused, naming the floor and asking to move it
off that height or to supply a mesh that meets it cleanly.

Set `fit_arcs=True` on eligible ball-end curved finishing operations such
as `Spiral` to fit constant-depth XY cutting runs. The planner bounds the
distance from the entire line run to each arc in both directions and
rechecks continuous clearance and path excess with that bound. Runs with
slope, rest or machining limits, and cuts requiring live-stock flute-depth
admission continue to use lines. The report counts fitted arcs. A run is at
one depth to within rounding (the heights of a pass lifted onto a level CAD
face come out a few 1e-15 mm apart, and a level facet's own corners likewise;
what they differ by is counted in the arc's band), and one arc takes up to
128 chords: a circle projected on a flat top is three arcs (#23; it was 284
lines). A `Spiral`, `Project` or `Morph` pass is chorded twice from the same
curve: at the whole path error, as without the option, and at 3/16 of it, to
leave room for the arcs. The passes themselves (how many, where, and how they
are linked) are those of `fit_arcs=False`. A pass is cut in the finer chords
only where the arcs make that fewer moves; where none fits, as on a sloping
plane, it is cut move for move as without the option, so `fit_arcs=True` adds
no blocks. Passes cut as arcs beside passes cut as chords are the stepover
apart to within the path error. Where the pass at the whole path error cannot
be planned, the finer one, which is proven on its own, is cut. Beside the
part, where the ball rests on the machining base and on no face, level runs
are fitted as well (#40): the ball cannot go below the base, so there is
nothing more to bound a chord against (a spiral round a 60 x 50 mm block: 209
arcs there for 850 of its 2,350 lines; the rest is where the ball rolls over
the block's edge).

`fit_helices=True` (with `fit_arcs`, #40) also fits runs that climb: a turn of
a spiral on a slope is cut as a helix, a G2/G3 block with a Z word, its
height linear in the angle about the arc's centre. What the run's own heights
are off that line is counted in the arc's band with its distance from the
run in plan, and each climbing chord is bounded against the part by its own
contact, in pieces where one support does not reach its ends. A spiral over a
20 mm dome on a 60 x 50 mm block, 0.5 mm pitch, posts in 379 blocks with it
where its lines were 8,418 (172 helices on the dome). Two things decide how
much is fitted. The mesh: the ball's path follows the facets, and an arc may
be half the path error (0.0025 mm by default) off its run, so on a mesh
coarser than that the path wanders more than a helix can follow (the same
dome meshed to 0.01 mm: 266 helices, and 3,045 of its 8,279 lines left);
give curved faces a mesh as fine as the arc's band if helices are wanted. And
the controller: a helix whose climb is under the post's output resolution is
refused at posting ("helix pitch collapses at output precision"), which is
why this is its own option. The report gives `fitted_helices`.

On `Parallel`, `fit_arcs=True` fits the rows of an axis raster in their own
vertical plane (#39): a row along X over a dome, a fillet or a cylinder is
arcs in the XZ plane (G18), a row along Y in YZ (G19). A row is otherwise
two points, split as it is cut wherever the path error needs it; with the
option it is first given the vertices an arc needs (points a cutter radius
apart, each stretch halved while the ball's height at its middle is more
than a quarter of the arc's band off the chord), and the fit and the proof
are then the same as for the other patterns, in the row's plane. Where no
arc fits the chords are merged again as far as the path error allows, so a
row over a flat is still one line. Measured on a 60 x 50 mm block with a
20 mm dome, 0.5 mm stepover: 9,365 chords to 405 arcs and 1,642 lines, the
dome left as the lines left it (within 0.006 mm); posted, each arc is one
`G2`/`G3` block in G18. Rows at `pass_angle_deg` lie in no machine plane and
stay lines, as do rows under slope, rest or machining limits. To retain
G2/G3 where the machine and post precision allow it, use
`LoweringOptions(native_arcs=True)`. Existing stock, machine and
decoded-program verification still apply to the posted output.

Links between passes: the rows of a to-and-fro `Parallel` raster are joined
at their ends by default (#39), at two stepovers: a row ends a stepover from
where the next begins, and the cut along the part between them takes the
place of a retract, a rapid and a new entry for every row.
`link_within_mm=0` turns that off (every row entered and left on its own),
and a value sets the reach. The other patterns are not linked unless asked:
`link_within_mm=` (#693; on `Parallel`, `Spiral`, `Radial`, `Morph`,
`Project` and `Pencil`) joins a pass to the one before by the straight way
between their ends where they are no farther apart than that, at most two
cutter diameters. The link is then a chord of the pass like any other: lifted
onto the part, split where it needs it, proven for clearance and path error,
and cut at the cutting feed. No link crosses what the slope limits or the
machining limits leave out; one may cross what the rest threshold left out,
where the stock is already down. The rows of a to-and-fro raster (not
`one_way`, whose rows start a row's length from where the last ended) are
also cut in the order that travels least: after each, the piece with an end
nearest, from that end, one a link reaches before one it does not. Rows that
slope limits cut into pieces are then cut piece by piece, down one side of
what divides them and back up the other, instead of row by row across it.
Other patterns keep their order and direction. The report gives
`linked_passes`, and `rows` counts the passes left. Measured: the `parallel`
benchmark's roof with `link_within_mm` at two stepovers, 41 retracts to 6,
427 mm of rapid to 21, cycle time 335 s to 175 s, the same material removed
and left; the shallow half of steep-and-shallow on a dome, 232 passes to 32
and 8.1 m of rapid to 1.0 m. `Scallop` and `Geodesic` link their own passes
and refuse the option.

Pass direction: rows run along `axis`, stepping from the low to the high end
of the other axis. By default they alternate (zigzag: the first row from the
low end of `axis`, or from the high end with `reverse=True`, the next one
back). `one_way=True` cuts every row in the same direction (the first row's):
after each row the tool leaves the stock, retracts, returns over the part at
`retract_z_mm` with a rapid and enters the next row from the same side. The
return is a link like any other (never a feed move over the surface) and is
checked as one: stock contact, fixtures and machine limits. It applies to
slope-limited and rest finishing rows too, and is refused for the other
patterns, which have their own direction. The rows are zigzag's rows, each
held to the same path error, safety margin and clearance proof (either way a
row lies between the exact no-gouge height and `safety_margin_mm +
path_error_mm` above it), so the surface left is zigzag's within that
tolerance; only the direction and the longer links differ. Other CAM systems
offer the same choice for parallel passes: Autodesk Fusion's Parallel strategy has a Direction parameter "to create only
climb cuts or only conventional cuts"
([Generate a Parallel toolpath](https://help.autodesk.com/cloudhelp/ENU/Fusion-CAM/files/3D-PARALLEL-STEPS.htm)),
and FreeCAD CAM's 3D Surface operation separates the `Line` cut pattern (one
direction) from `ZigZag`
([Surface.py](https://github.com/FreeCAD/FreeCAD/blob/920d14763241267340e755f3d3b6ece8ef60fa43/src/Mod/CAM/Path/Op/Surface.py)).
With one-way rows the uncut material is always on the same side of the tool.
The spindle turns clockwise (M3), so material on the right of the travel is
climb milling and on the left conventional: `axis="x"` cuts conventional and
`axis="y"` climb, and `reverse=True` swaps each. `cutting_sense="climb"` or
`"conventional"` sets `reverse` to match (it needs `one_way=True`, and a
`reverse` that disagrees is refused). (On a slope the ball also
cuts uphill or downhill; that depends on the surface, not on this option.)
The report has `one_way: true` when it is set.

`axial_stock_to_leave_mm` (#618) sets the floor stock apart from the walls'
(`stock_to_leave_mm`, which otherwise sets both), as established CAM's axial
and radial stock to leave.
- **Ball:** the ball rests on the part offset by the radial stock, then stands
  the difference higher, or lower. A wall keeps the radial stock, a floor the
  axial, and a plane at angle θ keeps radial + (axial − radial)·cos θ.
- **Proofs:** every clearance and accuracy proof runs on the path at the
  radial stock, exactly as without the option. The path cut is that proven
  path moved up or down by the difference. A centre moved by d is at most d
  nearer the part, so a lowered path still keeps the axial stock.
- **Flat and bull nose:** their radius and corner grow by the radial stock, and
  their tip lifts by the axial.
- Air omission and rest finishing measure heights with the axial stock.
- Arc fitting is not used when the two differ. Its two-ball tube assumes a
  single offset.
- The report gives `axial_stock_to_leave_mm` when it differs.

`contain_by` (#618) says what a containment (`Limits(contain=...)`) holds in,
as established CAM offers it ("tool inside the boundary", "tool centre on the
boundary", a contact-point boundary for finishing a selected area):
- `"cutter"`, the default, keeps the whole cutter inside.
- `"center"` keeps the tool centre inside, so the cutter may reach a radius
  past the boundary. Each sample's centre clears the boundary by half the
  sample spacing, so the whole stretch between samples is proven inside.
- `"contact"` keeps a ball's contact point with the part inside, so the
  boundary selects the finished area of the surface. The contact point is
  decided at each sample, at most a quarter of the ball radius apart, and must
  clear the boundary by half that spacing. Between samples it moves with the
  surface, and on a sharp concave edge it can jump. It is a selection of where
  to finish; the cut itself is lifted and certified against the part as
  everywhere. Ball end mills only.

Avoid areas always keep the whole cutter out. `contain_by` without a
containment is refused. The report gives `contain_by` when it is not
`"cutter"`.

`scallop_height_mm` (#618) sets the stepover from the finish wanted, in place
of `stepover_mm` (leave that 0), for every pattern that takes a stepover. Two
arcs of the cutter's round, radius `rc`, a spacing `s` apart on a flat leave a
cusp `h = rc - sqrt(rc^2 - (s/2)^2)`, so `s = 2 sqrt(h (2 rc - h))`. Its
first-order form `h ~ s^2 / (8 rc)` is the tool maker's (IMCO, "Adjustments
for Ball Nose End Mills"). A ball's round is its radius. A bull nose's is its
corner radius, which governs on slopes; on a flat its flat bottom leaves less.
Flat end mills leave no round scallop and are refused, as is a height of `rc`
or more. On slopes a raster's cusp grows with the slope, and
`slope_aware_stepover` keeps it. The report gives `scallop_height_mm` and the
`scallop_stepover_mm` it set.

`pass_angle_deg` (#618) sets the raster's pass angle in degrees from +X, in
place of `axis`. 0 and 180 are `axis="x"`, and 90 and 270 are `axis="y"`,
planned exactly as those. Any other angle runs the rows along it, taken in
0..180, and steps them toward the angle plus 90 degrees, to the rows' left.
One-way rows then cut conventional and reversed rows climb, as along X, and
`cutting_sense` sets `reverse` to match. Each row is its line's chord across
the stock grown by the ball radius, the same extent the axis rows have. A row
that only touches a corner's rounding is left out. The rows are cut and entered
as the other patterns' passes are, and `slope_aware_stepover` spaces them by
the slope across them. The angle applies to the raster pattern only, and an
`axis="y"` that disagrees with it is refused. The report gives
`pass_angle_deg` for an angle along neither axis.

Stretches of a pass that cut nothing are left out (`omit_empty_cuts`, on by
default for Parallel and every pattern; `False` keeps every pass whole). A
3-axis cutter's tip can never be lower than the part's highest facet over its
XY, less the mesh's `surface_error_mm`, plus `stock_to_leave_mm`. Where that is
above the original stock top, the whole cutter is above the stock there. A face
that is the stock's own top finished with stock to leave is the usual case: the
passes would run that far above it. Each facet's height is linear along a pass
segment, so those stretches are exact intervals, not samples. A stretch is
measured along the pass, across the ends of its segments, so a pattern pass made
of short chords loses its air as a raster row does (#626). An air stretch
shorter than the cutter radius is kept, since cutting through it costs less
than a retract. The rest of each pass is cut as its own pass, entered and left
as slope-limited passes are. The report gives `empty_cut_mm` and
`empty_cut_stretches` when any are left out (#613).

Set `slope_aware_stepover=True` to use the ball-end raster's `stepover_mm`
as the flat-surface maximum. Each interval is reduced by the cosine of
the greatest cross-track facet slope over its proposed strip and cutter
reach. This follows the [steep-area stepover approach in Autodesk Parallel
finishing](https://help.autodesk.com/view/fusion360/ENU/?contextId=MFG-REF-3D-PARALLEL-CMD).
The report records this option and the maximum generated row pitch.
Whole-target ridge height still requires the independent material check,
including at joins, fillets, and unreachable areas.

Depth: when the remaining stock stands no higher above `floor_z_mm` than the
cutting length, every pass is within the flutes. Where it stands higher (a
part taller than the flutes, after roughing), each feed move is checked
instead: the neck, shank and holder sections stay above the committed stock
under them, so only a pass that really cuts deeper than the flutes is refused
with a typed reach refusal naming the section, the obstruction's top and the
tip Z (the message names the move's start and end and the stock cell that
stands in the way). The check is conservative to whole stock cells: a cell
counts when it stands above a section's bottom and any point of it may lie
within the section's radius of the tool axis anywhere on the move. For a
straight move the distance is taken to the cell's own rectangle and the tip
height is the lowest along the stretch of the move that comes within reach
of that cell (both exact bounds); for an arc or helix it is the distance to
the cell's centre less its half diagonal, at the move's lowest tip. A cell
the edge of an earlier cut crosses keeps its full upper bound, so before
refusing, the move is also tried against the cutter sweeps already committed
(the proof described under [3D roughing](#3d-roughing-roughing-restroughing)): a
section whose whole sweep lies inside what earlier flat passes cut at or
below its bottom, or outside the stock, meets nothing. That is how a holder
passing a few tenths of a millimetre from a roughed wall, or a shank beside
the stock's outline, is admitted, and a pass that does meet the wall is
still refused, naming the cell. The stock sweep's own cutting-length check
judges straight moves by the same rectangle and tip bounds. `steep_and_shallow`
can then take the part's lowest point as its floor. Waterline is admitted the
same way.

Pass entries: a row (or a pattern pass, or a re-entry after a gap) is entered
by a vertical plunge only where the live stock under the cutter's lower face
stands no more than `tolerance_mm` above the entry. The stock cells bound
that: each cell counts up to its highest point at its nearest point to the
tool axis anywhere in the footprint. A cell whose upper bound is no higher
than the part's own highest point within it (plus `stock_to_leave_mm`) is
stock finished to size, which the cells cannot tell from the part: it is not
counted. That is the bound's resolution, and its cost: a plunge may touch up
to one cell's worth of slope-induced stock (the part's height range across a
cell, about the cell size times the surface slope). The run report gives the
largest such excess as `max_admitted_plunge_mm`. Where stock stands higher,
the pass is first entered from the side: back along its own first segment,
or straight away from the stock's box when it starts beside it, up to four
cutter radii, the cutter plunges where it meets no such stock (in air), the
machining limits allow the plunge and the lead, and the horizontal lead at
the entry height to the pass is proven clear of the part (`side_entries`).
Failing that, the pass is entered by the declared `entry=RampEntry(angle_deg,
min_length_mm=..., feed_mm_min=...)` (as `Flat`, `Pocket` and `Contour` take
it): the cutter comes down through air to the stock's top over the path the
ramp follows (the raster row's line, or the pattern pass's own path), then
zigzags down that path at the declared angle and feed, never below the
part's contact along it, every move proven clear of the protected part; the
report counts them as `ramped_entries`. A Scallop or Geodesic pass that
cannot be entered where it was given to start (a ramp cannot come down along
a path that climbs: the fill pass from a hollow's bottom out to its rim, a
ring that dips into a hollow) is taken from another end before anything is
refused: a ring from its highest point, then from each quarter of the way
round, its direction kept; an open geodesic pass from its other end
(`retaken_passes`). A pass too short for that ramp (it
would have to turn back on a span shorter than `min_length_mm`: a fragment a
fraction of a millimetre long where a pass meets the region's edge, #586), or
whose path has stock above the feed height, is ramped into along its lead-in
line instead, as Waterline enters its runs too short to reverse a ramp on
(#392): the line back along the pass's first segment from its entry (or
straight away from the stock's box when the entry is beside it), the line a
side entry leads in along. That is FreeCAD's ramp entry dressup's "path that
comes after the plunge", here the lead-in followed by the pass. The cutter
comes down through air to the stock's top over that line (at or below the
feed height), runs along it to where the ramp starts, and zigzags down it to
the pass's entry: every leg within the declared angle and, where it turns
back, at least `min_length_mm` long (one leg where the line is long enough;
the line is at most four cutter radii long, so a `min_length_mm` longer than
that leaves only a one-leg ramp), never
below the part's contact, every move proven clear of the protected part, and
the plunge, the move along the line and every leg within the machining
limits. The report counts them as `lead_in_ramps` (also in
`ramped_entries`). There is no fallback to a plunge. The operation is
refused, naming the operation's pattern (`geodesic finishing geo: ...`), the
pass, the stock above it and the fixes, when no entry is declared, when the
pass is one-way (a zigzag would cut back along the row), when the ramp fits
neither down the pass's path nor along its lead-in line, and when a ramp leg
is not clear of the part. Rough or rest-rough the area first so the finishing pass starts in
cleared stock, declare an entry, or use finer stock cells when the cell bound
is pessimistic (next to steep walls coarse cells can overstate the depth).

Flat and bull-nose end mills work too (raster and the spiral, radial and
project patterns). Their contact with each triangle is exact (facet, edge and
vertex), and every move between computed points is proven not to gouge: per
triangle, the contact along a straight move is concave, so its highest point
is found exactly and compared with the tool. Their finishing error is sampled
along each move (`max_sampled_path_excess_mm` in the report, where a ball end
mill reports the certified `max_certified_path_excess_mm`). Slope limits, rest
finishing, pencil and scallop passes need a ball end mill and are refused for
other cutters.

## Morph and flow finishing: `Morph`, `flow_paths`

`Morph(id, tool, surface, floor_z_mm, stepover_mm, clearance_z_mm, from_path,
to_path)` cuts passes interpolated between two XY guide curves (TracePaths,
both followed from their starts), no two neighbouring passes more than
`stepover_mm` apart anywhere: a blend between two edges or rails. Passes are
followed on the surface like `Project`, with the same proofs.

The two paths' directions matter: each pass goes from a point of `from_path`
to the point as far along `to_path`. Give both running the same way (two
rails both left to right). Two open paths that run opposite ways are joined
start to end, so the passes cross between them and the surface beside the
paths is left uncut; a path taken from a CAD edge has whichever direction the
model stores. camlib plans what was asked and says so with a `CamWarning`
naming the operation when the paths' ends are closer joined start to end
than start to start: reverse one path.

The stepover is measured seen from above, where the paths are farthest
apart. Two options change that (#43), both off unless asked for:

- `slope_aware_stepover=True` (ball end mills) measures it along the part,
  through the points the ball touches: more passes where the part slopes
  across them, and in a hollow, where the ball's contact moves farther than
  its centre; fewer on a dome, where it moves less. Between each two
  neighbouring passes the contacts are nowhere more than `stepover_mm`
  apart, and they are that far apart where the part makes them farthest;
  the passes are whole blends between the two paths, so elsewhere they are
  closer, as the part's shape makes them. Measured on a 12 mm hollow with a
  6 mm ball at 0.5 mm, passes across it: 0.67 to 0.86 mm between contacts
  seen from above (21 passes), 0.48 to 0.49 slope-aware (31 passes). Where
  the ball jumps from one face to another (a crease, the foot of a wall) the
  part between its two contacts is not its to cut, and adds no passes. The
  contacts are taken with the contact normal averaged over half the ball's
  radius along the way across, because on a triangle mesh the contact hops
  from facet to facet. The report gives `morph_levels`, the number of
  blends.
- `skip_crowded_passes=True`: where the paths close in, the passes crowd
  (half as far apart where the paths are half as far apart). A pass is then
  left out over the stretches where the passes that stay either side of it
  are within a stepover of each other: every other pass first, then every
  other of those left, and so on. What is cut is nowhere more than a
  stepover from the next pass and, apart from short stretches kept so a pass
  is not broken up (less than two stepovers long), not less than half of
  one. Both paths are always cut whole. Each kept stretch is a pass of its
  own, entered and left like any other. The report gives `morph_left_out`
  (stretches) and `morph_left_out_mm` (their length seen from above). The
  two options work together: the crowding is then judged along the part.

A region with four boundaries takes two more paths (#43):
`start_side_path=` from `from_path`'s start to `to_path`'s start, and
`end_side_path=` from `from_path`'s end to `to_path`'s end (either may be
given running the other way; both or neither; a side that does not join the
paths' ends is refused by name). Every pass then starts on the first side
and ends on the second, blended between all four boundaries: the bilinearly
blended Coons patch (S. A. Coons, *Surfaces for Computer-Aided Design of
Space Forms*, MIT MAC-TR-41, 1967), which moves each straight blend by what
the side curves are off the straight lines between their ends. With straight
sides it is the two-path morph. The stepover is then measured along the
curved lines across the passes, and no two neighbouring passes are more than
`stepover_mm` apart along them. camlib does not check that the four
boundaries enclose a region without folding over: paths that cross give
passes that cross.

`camlib.cadquery.flow_paths(face, stepover_mm=..., ball_radius_mm=..., along="u")`
turns a CAD face's own parameter lines into XY paths at most `stepover_mm`
apart (seen from above), for `Project`: flow finishing that follows the face's
shape. The face only shapes the passes; the surface mesh decides the heights
and the clearance proof. `slope_aware_stepover=True` (#43) measures the gap
between the lines on the face itself instead of seen from above, so they are
at most `stepover_mm` apart along a sloped face (lines that far apart seen
from above are 1 / cos(slope) farther apart on it); with `ball_radius_mm`
the ball touches the face on those lines, so that is the spacing of the cut.

`ball_radius_mm` is required: it says where the ball goes on each line.
`Project` puts the ball's centre on its paths, and on a sloped face the ball
touches the face R x sin(slope) inward of its centre. With the ball's radius
(the Project tool's), each path point is the face point moved out along the
face's outward normal by that radius, so the ball resting there **touches the
face on its line** (contact lines, as `Geodesic`'s contact mode); the passes
then reach the face's lower edge and finish it wherever the ball can reach
(#584: a 51-degree cap's foot was left at the roughing allowance over a band
about 2 mm wide). A face that faces down where a line runs (an undercut), or
has no normal at a sample, is refused by name. Contact lines along a sloped
face's edge lie outside the face seen from above, by up to R x sin(slope):
where the face reaches the stock's edge, such a line is just outside the
stock's XY, and `Project` cuts it as it does any other (a path may run up to
the cutter's radius outside the stock, as the other patterns' passes do; one
that goes farther, where the cutter meets no stock, is refused naming the
point and the stock's extent). `ball_radius_mm=None` keeps
the ball's centre on the lines: a band of about R x sin(slope) along a sloped
face's lower edge is then never touched, and nothing reports it.

## Flat-area finishing: `Flat`

Optional `floors` selects horizontal CAD trims in work coordinates as
`FlatFloor(z_mm, region)` values. The region carries its outer loops,
holes and boundary error. `camlib.cadquery.flat_floors(shape)` exports
upward horizontal faces using the analytic CAD floor exporter. Each
selected height must match a horizontal level on the supplied mesh.
The trims shape the insets and the engine proves overhang at open outlines.
The mesh remains the clearance authority and supplies a conservative
entry shadow. Omitting `floors` uses the mesh-derived levels.

`finish_walls=True` schedules the outermost contours beside raised walls
after the floor passes at each level. They keep `radial_stock_to_leave_mm`
and the floor's axial allowance. Every contour uses the ordinary tool,
part, limit and live-stock checks. An explicit request with no reachable
wall or with an unproven wall contour refuses. See Autodesk's
[2D Offset Roughing reference](https://help.autodesk.com/view/fusion360/ENU/?contextId=MFG-REF-2D-POCKET-CMD)
for floor selection, wall passes and radial stock to leave.

Required: `surface`, `floor_z_mm`, `stepover_mm`, `clearance_z_mm`. Finds the
horizontal faces above `floor_z_mm` (faces within `level_tolerance_mm`, 0.001,
form one level) and finishes each level at its exact height plus
`stock_to_leave_mm`, top level first, with a flat center-cutting end mill in
contour-parallel offset passes, outside in. Every pass is climb milled with a
clockwise spindle: cut outside in, the stock still to cut lies inward of each
ring, so outer loops run clockwise and hole loops counter-clockwise, keeping it
on the right of travel. The region of tool centres resting on a level is the
level's shadow grown by the radius less one stepover (none at a stepover of a
radius or more), so past an open edge the outermost pass runs that far outside
the face and its disk takes one stepover of it like every later pass, minus the
shadow of everything standing above it grown by the radius plus
`radial_stock_to_leave_mm` (default 0) plus its stated errors, so near walls
the tool stays a radius plus the radial stock away and cuts only the horizontal
faces: the walls keep their radial stock for a wall finish. Flat covers small
notches between straight facets of the protective shadow with a
validated outer envelope before expansion. This can only add protection, with
the displacement included in the boundary error, and the cuts are still
checked against the original part. An erosion that fails to advance or leaves
area beyond the component's geometric depth limit refuses the operation.
The inward offsets at
0, `stepover_mm`, 2 `stepover_mm`, ... are the passes; after the last one, a
core deeper than a radius is covered by half-step passes while it lasts, and
where an offset pinches off in a corner between two boundaries of the region
(the surviving ring stretches more than a diameter apart) a half-step pass is
added too, so the disk covers every reachable flat point at stepovers up to the
cutter diameter. An inner pass is planned only while floor remains deeper than
the passes before it reach (more than a sliver thinner than the offset kernel's
stated error, which it cannot tell from a line), and it is cut only along the
stretches whose disk reaches that floor, less what the passes already kept at
its depth sweep. Each kept stretch's sweep is taken as one region, the disk
swept along the whole connected stretch (short arcs by chords within the
planar kernel's chord error, longer arcs on their own by chords of at most
0.01 mm sagitta, the radius reduced by the chords' sagitta), never more than
the disk covers; along a finely faceted wall a stretch has thousands of
strokes.
Floor remaining between those cutter sweeps stays eligible for
subsequent passes, even where the remaining strip is narrow. A gap between two kept stretches is cut through when that
takes no longer than a new entry's descent from the feed height at the plunge
feed, or is at most two stepovers. Offset loops are cut as arcs (the offsets'
cavalier bulges), an arc proven by its chords, each chord held to the same
proof with radius r + sagitta, and emitted as arc blocks when every chord
proves; when a chord fails, the arc's circumscribed polygon (tangent edges
whose vertices stray at most 0.005 mm outside the arc) is tried next, each edge
proven as a straight cut, before falling back to the chords; a chord that
cannot be proven is halved down to a sixteenth of the loop, and what still
fails is dropped into `dropped_length_mm`, the loop continuing as open pieces.
A cut is kept only where the highest point of the part under the tool's swept
disk is not above the cut (computed exactly per facet). Per connected
component, nearest first, the passes are cut at growing offset depth (the
outermost ring first); at the same depth outer boundary loops before hole
loops, then nearest first, and each loop starts at its vertex nearest the tool.
Where the offsets split a level into separate areas (the strips either side of
a boss), each area is finished, outside in, before the tool crosses to the
next: a loop or a kept stretch of one waits only for the shallower ones whose
swept disk overlaps its own, and of those whose turn has come the nearest is
cut next. This order is used when it needs fewer entries than the plain depth
order, or as many with less travel. Kernel artefacts are not cut as moves of
their own: a run of strokes on one circle (straight chords, or chords mixed
with micro-arcs) is refitted as one arc, and a straight stub under 0.005 mm is
absorbed into its straight neighbour. Consecutive pieces join into one chain by
a straight link at the cut height and cutting feed when the link is at most two
stepovers long, passes the same proof and lies inside the machine limits;
otherwise the chain ends (retract, new entry). Where a side of the chain's
first pass has no live stock above the cut (beside an open edge, or floor
earlier passes have finished), the chain is entered by a vertical plunge
through air and a quarter-circle lead-in of the tool's radius, tangent to the
pass at its start: flat at the cut height and cutting feed when the plunge
point lies a radius beside the face, otherwise a helix that stops above the
finished floor (radius × √2 × the tangent of the declared ramp angle) and
descends to the pass at no more than the ramp's angle over its chord, at the
ramp's feed (with no ramp declared that side does not qualify). The arc is
proven clear of the part by its chords at radius r + sagitta and must lie
inside the machine limits. A chain ends with a flat tangent quarter-circle
lead-out of the tool's radius where the disk at its end touches no stock above
the cut; otherwise it retracts at the pass's end. The report counts them as
`arc_lead_ins` and `arc_lead_outs`. Every vertical plunge that lands in air
(side entries, arc lead-ins, plunges at a chain's start) stops a tool radius
higher and a radius back along the move that follows, and turns to horizontal
on a quarter circle of the tool's radius in the vertical plane of that move
(one XZ or YZ arc when the move runs along X or Y, otherwise its chords within
5 microns), at cutting feed; the span is proven clear of the part and of live
stock at the landing height and inside the limits, otherwise the plunge comes
straight down. The report counts these as `rounded_plunges`. Because a rounded
plunge reaches the floor moving sideways, a plunge may also land over the
level's face where no stock stands above the pass: there the arc lead-in is
flat, and a pass start with no stock above it is plunged and turned instead of
ramped. A helical lead-in, or a ramp, is used only where the turn does not fit.
Otherwise a chain is entered beside the level's face where the flat is open
(side entry in air): the tool rapids over a point a quarter to two radii
outside the chain's first loop, away from the region, where no stock stands
within the disk above the cut, plunges vertically through air to the cut height
and leads in at cutting feed. Where no such point exists it plunges vertically
at the chain's start when no live stock stands above its height there (within
`tolerance_mm`). A pass start under no more stock than an arc ramp can take is
entered by one smooth descent along the pass's line, as with a plunge and an
arc lead-in: the tool plunges through air, an arc of its radius turns it to the
declared ramp angle above the stock, a straight leg at that angle goes through
the stock, and an arc of its radius turns it level onto the pass. The stock is
never met steeper than the declared angle, and the whole descent starts at most
four tool radii behind the pass start (about half a millimetre of stock at 3
degrees). Where the stock beside a wall is too tall to ramp along the pass, the
arc ramp comes down beside the pass start on its open side instead and the tool
turns into the pass on a level arc lead-in. A closed lap with no such room at
its start is entered the same way at the middle of one of its straight sides,
and the lap starts and ends there. Deeper stock is ramped along the pass as
follows. Where stock does (roughing left it, or the stock was not cut there
yet), the chain is entered by a ramp, and only if the operation declares
`entry=RampEntry(angle_deg, ...)`: the tool plunges through air to the top of
the live stock over the stretch of the chain's first loop the ramp travels (the
highest cell bound anywhere along that stretch; the whole loop when the ramp
has to reverse on it), then zigzags down along that loop at no more than the
declared angle (over each move's chord, so a leg along an arc descends a little
shallower) and at the entry's `feed_mm_min` (default the plunge feed); a zigzag
that has to reverse needs the entry's `min_length_mm`. Every ramp point lies
above the proven loop, so it clears the part like the loop does; the report
counts ramped chains as `ramped_entries`. Nothing is plunged into stock on any
path: a chain with stock above it and no declared entry, a ramp that does not
fit (too short a loop, an angle too shallow for the loop, or stock above the
feed height) is refused, naming the chain, its length and the stock above it.
The `flat` benchmark runs on a blank roughed to 0.1 mm over the flats and
declares a 3 degree entry. The report gives the levels, `loops` (closed offset
loops planned), `rows` (loops cut, counting the open pieces a split loop
leaves), `runs` (chains), `links_at_depth`, cut length, `runs_completed`,
`ramped_entries`, `arc_ramps` (arc-ramp entries, also counted in
`ramped_entries`), `arc_lead_ins`, `arc_lead_outs`, `rounded_plunges`, and any
length that could not be proven clear (`dropped_length_mm`). `axis` is still
accepted so old jobs load, but no longer orders anything.

## Spiral, radial and project finishing: `Spiral`, `Radial`, `Project`

Same surface engine, parameters and checks as `Parallel` (ball end mill;
every chord between computed points is certified for path error and
continuous clearance), along other XY patterns:

- `Spiral(..., stepover_mm, clearance_z_mm, center_mm)`: one Archimedean
  spiral, ring pitch `stepover_mm`, inward by default (`outward=True`,
  `clockwise=True` to change). `inner_radius_mm` (0) and `outer_radius_mm`
  (default: reach the whole stock) bound it. The planner uses portable math
  for the radius, angle increments and XY vertices before clipping the spiral
  to the stock. Suits round, domed areas. `slope_aware_stepover=True` (#40,
  ball end mills) keeps the turns `stepover_mm` apart along the surface: the
  pitch at each radius is the stepover times the least cosine of the
  surface's slope along the radius there, taken from the part's facets
  within the cutter's radius of that ring and never under-estimated, so the
  scallop on a dome's sides is that of its top (measured on a 40 mm dome
  with a 6 mm ball at 0.6 mm: 0.038 mm left on the sides against 0.025 on
  the top with the fixed pitch, 0.020 against 0.024 slope-aware, for 1.4
  times the cutting). The report gives `spiral_least_pitch_mm`; a surface so
  steep along the radius that the pitch falls below the planning tolerance
  is refused by name.
- `Radial(..., clearance_z_mm, center_mm, angular_step_deg)`: straight spokes
  from the center; the step is rounded down so spokes divide 360 evenly,
  starting at `start_angle_deg` (0).
  `inner_radius_mm` avoids overlapping spokes at the center; `alternate`
  (default) runs every other spoke inward to shorten links.
  `max_stepover_mm=` (#41) bounds the spacing between neighbouring spokes,
  measured along the surface: spokes of `angular_step_deg` alone are as far
  apart as the radius makes them, and farther along a surface that slopes
  across them. With the bound, a shorter spoke is added half way between two
  neighbours over the radii where they would be more than `max_stepover_mm`
  apart, and between those again, so `angular_step_deg` is then the coarsest
  spacing (60 or 90 degrees is usual) and no spoke runs where its neighbours
  are already near: the centre is not cut over and over. The slope across
  the spokes is taken from the part's facets and never under-estimated (the
  steepest within the cutter's radius of the wedge between two spokes, over
  rings a `max_stepover_mm` wide), so the bound holds everywhere the ball
  rests; a surface too steep across the spokes for 65,536 times the spokes
  is refused by name (finish it with a waterline, or limit the slope). With
  `alternate` the spokes are then cut as one path, band by band of the
  radius: out along one, across to the next (no farther than the bound), in
  along it. A spoke starts on a ladder of radii 1.19 apart, so a little
  earlier than it needs. The report gives `radial_spokes_added`,
  `radial_halvings` and the bound as `row_pitch_mm`. Measured on a 62 mm
  dome with a 6 mm ball and a 0.5 mm bound, spokes from the dome's top:
  17.8 m of cutting in one path, every reachable point within 0.025 mm of a
  pass; 360 spokes a degree apart cut 14.2 m in 360 passes and are 0.63 mm
  apart at the rim.
- `Project(..., clearance_z_mm, paths)`: `TracePath` lines and arcs followed
  on the surface, with the ball resting on it (plus `stock_to_leave_mm`).
  The paths are not offset by the tool radius and must lie within the stock.

Patterns are clipped to the stock grown by the cutter radius. Each run
starts with a vertical plunge onto the surface at `plunge_mm_min` and ends
with a vertical retract (rows of `Parallel` enter from outside the stock).

The spiral guide's point buffer is checked against the planning memory budget
before allocation. Its angular sampling gets finer as the radius grows; if
the complete buffer does not fit, planning refuses with the memory diagnostic.
Generation also refuses before an append could grow beyond that checked buffer,
including when floating-point stepping exceeds the estimated point count.

### Scallop: `Scallop`

`Scallop(id, tool, surface, floor_z_mm, stepover_mm, clearance_z_mm)` cuts
offsets of the surface's boundary measured along the part, `stepover_mm`
apart, so the stepover, and with it the scallop, is the same on steep and
shallow areas alike (the usual scallop / constant-stepover strategy). The
passes are the exact iso-curves of the distance along the part from the
boundary of its upward faces: the planner of [`Geodesic`](#geodesic-geodesic)
with `seed="boundary"`, in contact mode, with its certified coverage, fill
passes and report (`report["geodesic"]`), and every chord lifted and checked
like `Parallel`. Only the surface is cut: where the surface mesh has no
faces (stock beyond the part seen from above), the machining base at
`floor_z_mm` is left as it is, as with `Geodesic`; `Parallel` and `Spiral`
cut it.

The stepover is a stepover on the part (#44). Until then it was measured
over a grid of the ball's centres, which is a stepover on the surface the
centre moves on, the part's grown by the ball's radius: on a dome of radius
R the passes were R / (R + r) of the stepover apart on the part (measured
0.4345 mm for 0.5 on a 20 mm dome with a 3 mm ball: 13% more cutting than
asked for), and in a hollow of radius R they were R / (R - r) of it apart
(0.667 mm for 0.5 in a 12 mm hollow), so the scallop there was higher than
the stepover's. Measured now on both, from the cut: the median distance
between neighbouring turns is the stepover to within 0.001 mm; in the hollow
99% of the cut is within 2.5% of it, and the widest is 6% over, in the half
millimetre below the hollow's rim, where the ball rolls over the edge.

Direction: the passes work inward, so the side of each pass further from the
boundary is the surface still to cut. `cutting_sense` is `"climb"` (the
default) or `"conventional"` with a clockwise spindle: that surface on the
cutter's right or on its left, on every pass (round a dome, climb runs
clockwise seen from above). Each pass is turned from the distance on both
sides of it. Holding one sense means an open pass cannot be cut back along
the next one, so there are more links than `Geodesic` makes, which cuts
either way; where a pass cannot be entered as it is turned (stock stands
over its start and its path climbs from there) it is taken from another end
before anything is refused (`retaken_passes`: an open pass is then cut
against the sense).

Set `intrinsic_spacing=True` for the earlier measure along the surface the
ball's centre moves on (the exact distance on the triangulated ball-centre
samples; in Rust, `FinishPattern::ScallopIntrinsic`), with the grid's contour
interpolation. Its stepover is the guide spacing of the tool's centre, not
the spacing on the part: closer than asked on a boss, farther in a hollow.

### Geodesic: `Geodesic`

`Geodesic(id, tool, surface, floor_z_mm, stepover_mm, clearance_z_mm, seed)`
cuts passes whose contact paths are `stepover_mm` apart measured along the
part's surface (contact mode, as Cimatron and ModuleWorks define geodesic
contact paths), so the stepover, and with it the scallop, stays even on
steep and shallow areas alike. `seed`:

- `"boundary"`: passes work inward from the drive surface's boundary;
- `("point", (x, y))`: rings around the surface point there, the first half
  a stepover out;
- `("curve", ((x, y), ...))`: the curve's surface points are the first pass,
  the others follow it along the surface.

How it is computed:

- **The drive surface** is the target mesh's upward-facing triangles: the
  faces a three-axis ball can touch, welded into one connected mesh. Its
  boundary (open edges, and edges against walls or downward faces) is
  explicit: passes end there, never rolling over an edge. A flat face that
  comes as a fan of long slivers (a floor round the foot of a dome, a top
  with a filleted rim: 64 triangles or more in one plane, half of them
  longer than 32 stepovers) is triangulated again in its own plane with
  triangles about 8 stepovers across (#118): the same surface, so the same
  distances, but a wave front crossing it leaves far fewer windows. The
  report's `flat_fans_remeshed` and `flat_fan_triangles_given` count them.
  On a 120 x 100 mm block with a 15 mm dome at a 0.5 mm stepover this took
  the plan from 152 s to 34 s from a point seed and from 88 s to 24 s from
  the boundary, with the same coverage.
- **The distance** is the exact geodesic distance on that mesh (window
  propagation: Mitchell, Mount and Papadimitriou 1987; Surazhsky et al.
  2005), from polygonal sources (Bommes and Kobbelt 2007). Within a face it
  is the minimum of point-source and line-source distances, each valid in
  its own region, so iso-curves are found exactly; a straight chord through
  the air is never used.
- **The passes** are the exact iso-curves at `(k + 1/2) x stepover` from a
  point seed (`k x stepover` from a boundary or curve seed), as polylines
  within a quarter of `path_error_mm` of the curve (the cutter path's
  smoothing takes another quarter: each pass within half the path error of
  its level, so neighbouring passes are the stepover apart within the path
  error). Smoothing uses the same distance calculation on each platform so
  its chord weights and displacement limit give reproducible vertices for
  the same input polyline. Where an iso-curve turns back
  inside one triangle (it rounds a corner where the nearest source changes)
  the triangle is split until each piece is a simple arc.
- **Coverage** is certified, not estimated: every point of the drive surface
  is proven to lie within half a stepover (plus the path error) of a pass by
  the exact distance from the passes themselves (branch and bound over each
  face's distance functions). Where the levels leave a point farther than
  that (a peak between levels, the sharp corners of offsets from a
  boundary, a ridge), a fill pass is added there, and fills along one ridge
  are chained into a single pass along it (the medial axis of a pocket-like
  region: corner bisectors and a centre line).
- **Cutter positions**: ball centre = contact + R x the surface normal (the
  vertex normals interpolated, so a faceted mesh does not shake the path).
  Where the normal jumps (a convex crease or corner) the ball rolls round the
  point: its centre sweeps the arc between the two normals. Along a crease
  the pass runs on, the normal cone's bisector is used; along the drive
  surface's boundary, the boundary face's own normal. Positions are lifted
  onto the part with the certified ball contact; where the ball cannot touch
  a stretch of a pass (a concave crease narrower than the ball) the pass is
  trimmed exactly there and bridged straight only across a gap no wider than
  the ball, otherwise split.
- **Linking** stays down wherever the dropped ball touches the drive surface
  all along the link: a tangent lane change to the next ring (entered two
  gaps on, a 1:2 slope), else a straight link of at most two stepovers, else
  along the boundary pass or back along the ring just cut; only otherwise a
  retract.

At a near-perpendicular crossing of a facet edge, the pass endpoint retains
its distance along that edge during coverage verification. This prevents
spurious gaps on split faces. In each face subdivision, a lower bound rules
out distance functions that cannot be nearest before clipping their regions.

Cancellation is checked while constructing a level, including subdivision
inside one facet, path chaining and simplification. A cancelled contour returns
an error; its partial paths cannot become a successful plan.

Verification, independent of the distance field, in the operation report
(`geodesic`):

- `spacing_mm` [min, mean, max]: the geodesic spacing between neighbouring
  passes' achieved contacts, computed afresh by dropping the ball along the
  cutter path as cut (at most a quarter stepover apart, not only at its
  vertices), from each pass's contact chains to the next.
- `planned_coverage_mm`: the certified bound above.
- `unreachable_samples`: pass vertices whose intended contact the ball
  cannot touch (the certified drop lifts it above that contact by more than
  the mesh's surface error): a concave crease narrower than the ball. No
  stepover is owed where no position touches, so they are left out of the
  spacing and counted, not hidden; `bridged_spans` counts the trimmed gaps
  bridged.
- `off_drive_samples`: achieved contacts on a wall or the base.
- `over_stepover_samples` and `flat_scallop_estimate_mm`, a flat-surface
  estimate of the scallop at the largest spacing. Convex areas leave more,
  concave areas less, and creases are not modelled. The material check is
  authoritative for residual stock.

Nothing is rescaled to fit. Limits, so that what it cuts is clean:

- **Slope.** The drive surface is the faces within `slope_from_deg` ..
  `slope_to_deg`, and for `Geodesic` `slope_to_deg` defaults to 80 (not 90):
  where the ball touches near its equator (the foot of a fillet into a
  wall), a hair of sideways movement moves it far up or down, and the cutter
  would chatter along the wall. Steeper areas and walls belong to
  `Waterline` (or steep-and-shallow). The passes are planned inside the
  range, not cut afterwards.
- **Mesh.** The surface mesh must be a clean tessellation: triangles thinner
  than a thousandth of its surface error (a tessellator's fan of slivers at a
  sphere's pole, say) are refused with their location, since no distance
  across them is reliable. So is a hole in the upward-facing surface made only
  of triangles narrower than the surface error that do not face up (#583):
  such a triangle's orientation is below the mesh's accuracy, so it is no
  wall, and the hole it would leave would ring the passes round it, start the
  boundary seed there, and make the ball touch hundreds of slivers at once.
  `export_surface_mesh` puts a sphere's pole off its face (see the CadQuery
  adapter): a face within 80 degrees of its pole is meshed on the turned
  sphere, and one that reaches its equator (a hemisphere, a whole sphere) is
  first cut along the circle 45 degrees from the pole (#599). A face it could
  not do that to keeps its pole and is listed, with the reason, in the mesh's
  `source["sphere_poles_kept"]`; repair such a mesh.
- **Memory.** The exact distance fields (the seed's, the fills', and the
  verification's, one per level) are checked against the memory budget
  (`CAMLIB_MEMORY_BUDGET_BYTES`, else the free memory of the system and the
  container) while their sources are inserted and while they propagate; a
  plan that does not fit is refused, never killed part way. A field grows as
  it is built, so the refusal says what there is and how far the field had
  come (`geodesic distance windows outgrew the 1.5 GiB available after
  920000 of 5470648 source pieces`), not a need. The verification's sources
  are the points where the ball touches the surface, one per place it
  touches: on a fan of slivers (a sphere's pole kept on its face) it
  touches once, not every sliver within its tolerance (#599). If the engine process is killed anyway (by the system's
  out-of-memory killer, say), the error says so and names the operation it
  was running.
- **Concave creases** narrower than the ball (a sharp internal corner) cannot
  be reached in contact mode: the passes are trimmed there and bridged
  straight (reported as `unreachable_samples` and `bridged_spans`). For such
  parts use `mode="tool_centre"`, which runs smoothly over them.

`mode="tool_centre"` (explicit; the default is `"contact"`) measures the
stepover along the surface the ball's centre moves on instead of the part's
surface (Cimatron's "tool center", ModuleWorks' geodesic tool-centre paths).
That surface is the certified drop's ball-centre height, sampled a quarter
stepover apart wherever the resting ball touches the drive surface as
contact mode lets it (rolling over the edges between its faces, never off
its boundary), its edge found exactly by bisection, and triangulated; the
same exact distance, certified coverage, fills and links run on it, and the
passes are the cutter path itself. It runs smoothly over internal corners
the ball cannot reach into (a concave crease narrower than the ball), where
contact mode leaves a band. Equal centre spacing is not equal contact
spacing: it differs by (rho +- R) / rho with the curvature (closer contacts
on convex areas, merging in a crease, jumping across it). The report gives
`mode`, `centre_spacing_mm` (measured on that surface, from each level's
passes to the next) and `spacing_mm` (the contact spacing it produces).

To see how a plan was built, set `CAMLIB_GEODESIC_TRACE` to a file path (or
`-` for standard error): it records the planning phases and their times,
each coverage round and the fills it adds, positions that cannot touch their
contact and why, links that retract, and verification samples narrower than
the stepover. It is off by default and costs nothing then.

### Pencil: `Pencil`

`Pencil(id, tool, surface, floor_z_mm, clearance_z_mm, min_angle_deg=20,
sample_mm=None)` follows the concave creases (inside corners, valleys) where
the ball touches two faces at once. On a grid of ball contacts (`sample_mm`,
default a quarter of the tool radius) a crease is where the contact normal
turns by at least `min_angle_deg` and, across it, one contact point lies
above the other side's tangent plane; convex edges, around which the ball
rolls, are not creases. Creases are located by bisection to `path_error_mm`,
linked into polylines, and cut like `Project` paths (every chord lifted and
checked). Creases shorter than the tool radius are skipped.

The grid only finds the creases; it does not place them (#45). Each chord
between two crossings of the grid is refined: the crease is located again on
the line across the chord's middle, and where it lies more than
`path_error_mm` off the chord the point is added and both halves are refined
in turn. A crease is then within `path_error_mm` of where the ball touches
both faces whatever `sample_mm` is (measured on a crease of radius 17 mm:
0.023 mm inside it at `sample_mm=1.5` before, the ball 0.03 mm up the face;
within 0.007 mm at the default 0.35, at 1.5 and at 3 mm now). Beside a wall the crease is held
off the wall by twice `path_error_mm`. `sample_mm` still has to be fine
enough to find a crease at all: one shorter than a cell between two samples
that rest on the same face is not seen. The report gives
`pencil_points_added` and `pencil_unrefined_chords` (chords on which no
crease point was found in between, at a chain's end or where creases meet:
those are as the grid left them).

The chains are cut in the order that travels least: after the first, each
time the one with an end nearest where the last stopped, an open chain from
that end and a closed one from its nearest point.

With `rest_threshold_mm`, an optional `rest_stepover_mm` adds guides on
either side of each crease, `rest_passes` of them a side (1 when not given),
`rest_stepover_mm` apart seen from above: the passes that clean the corner a
larger ball left. The spacing must be positive and at most the ball radius.
They are cut from the farthest in, one side and then the other, and the
crease last, so the crease pass, where the ball bears on two faces at once,
has the least left to cut. Only spans that reach committed remaining stock
pass the existing rest filter, and every flank follows the same entry,
surface and clearance checks as the centre pass. Inside a bend tighter than
its offset a guide is cut short where it would fold back over the passes
nearer the crease. Measured on the corner between a floor and a dome's foot
that a 10 mm ball cannot reach, cut with a 6 mm ball at 0.5 mm: the crease
pass alone leaves 0.13 mm on the floor and 0.11 mm on the dome; with
`rest_passes=2`, 0.023 and 0.031 mm (of which 0.010 to 0.015 is the
planning margin: the ball is planned larger by the mesh's error and the
safety margin). The guides are moved seen from above, so a face the ball cannot
rest on from above gets none: beside a vertical wall the passes clean the
floor, and what the larger ball left on the wall is for `Waterline` with
`rest_threshold_mm`. The material checker still determines remaining stock.

### Rest finishing

`Parallel`, `Spiral`, `Radial`, `Project`, `Pencil`, `Scallop` and `Geodesic` take
`rest_threshold_mm` (off by default). With it, passes are kept only where the
ball would reach more than that far into stock that certainly remains above
the target (plus stock to leave) after the preceding operations: rest
machining from the stock model, whichever tools left the material. It uses
the stock's lower bounds, so detection is limited by the stock cell size
(use a finer stock for finishing). It needs the stock, so it runs in a job
after the operations that left the material.

### Slope limits and steep-and-shallow

`Parallel`, `Spiral`, `Radial`, `Project` and `Waterline` take
`slope_from_deg` (0) and `slope_to_deg` (90): the usual contact-angle limits.
The angle is between the tool axis and the ball's contact normal (0 on flats,
90 against vertical walls). Passes are kept only where it lies within the
limits (located to within a quarter of the tool radius); each kept run starts
with a vertical plunge onto the surface. What the limits leave out of a
pattern is counted in the report, never dropped unsaid (#42):
`skipped_by_slope`, and likewise `skipped_by_rest` (stock already within
the rest threshold) and `skipped_by_limits` (the cutter outside the
machining limits), each with its length along the pattern in plan and its
number of stretches. Over a convex edge the contact
normal turns gradually, so a shallow pass may roll over the edge until the
limit.

The contact is the one the tool has where it is. A drop-cutter pass
(`Parallel`, `Spiral`, `Radial`, `Project`) rests on the part from above, so
its contact is the dropped ball's. A `Waterline` pass is on its level: its
contact is the nearest point of the part to the ball's center at that level,
90 degrees against a vertical wall at any height below the wall's top edge, a
face's own slope on a sloped face, the roll-over angle on an edge. (A ball
dropped at a wall's foot lands on the floor, which would call the wall flat.)
Where the ball touches a wall and a floor at once, as on the level that
finishes a wall down to its floor, both contacts count, and the contour is
kept if either lies within the limits. With both definitions a steep pass
above `t − o` and a shallow pass below `t + o` cover every reachable surface
with the declared overlap.

`camlib.steep_and_shallow(id, tool, surface, floor_z_mm, clearance_z_mm,
top_z_mm=, bottom_z_mm=, stepdown_mm=, stepover_mm=, threshold_deg=45,
overlap_deg=None, shallow="parallel")` returns the two operations of the usual
steep-and-shallow strategy: waterline where the surface is steeper than
`threshold_deg` and parallel (or spiral, with `center_mm`) where it is
shallower.

The two meet on the curve where the ball's contact slope is `threshold_deg`
(#47). Each operation's passes end on that curve wherever its own pattern
meets it, so between their ends the surface would be cut by neither. With
`overlap_deg=None` (the default) the shallow operation cuts one more pass
along the curve itself (`slope_boundary_pass=True` on `Parallel` and
`Spiral`, with `slope_to_deg` below 90; the report gives
`slope_boundary_passes`), cut after its other passes and subject to the rest
threshold and machining limits like them. No band is cut twice. Measured on
a dome whose slope runs from 0 to 51 degrees, 6 mm ball, 0.5 mm steps,
threshold 30, as the distance from the part to the ball at its nearest
(0.0125 mm of it is the planning margin):

| | Left at 28 to 32 degrees | Left either side | Cut by both | Cutting |
|---|---:|---:|---|---:|
| `overlap_deg=5` | 0.023 | 0.022 to 0.026 | all of 25 to 35 degrees | 8,570 mm |
| `overlap_deg=0` | 0.040 | 0.022 to 0.026 | nothing | 8,020 mm |
| `overlap_deg=None` | 0.028 | 0.022 to 0.026 | nothing but the pass | 8,100 mm |

The curve is found on the surface mesh, where the slope changes facet by
facet, so the line where it is exactly the threshold wanders by a facet's
width; the pass is that line smoothed over a ball radius. There is no such
pass where the slope jumps (a crease, the foot of a wall, the part's edge)
or where the ball only rolls over a sharp convex edge: the passes of both
operations end at those themselves.

A number for `overlap_deg` gives the earlier behaviour: waterline above
`threshold_deg − overlap_deg`, the shallow passes below `threshold_deg +
overlap_deg`, the band between cut by both, and no pass along the boundary.

With a ball-end tool assembly and parallel passes, opt into shared spacing
with `transition_scallop_mm=`. This caps the authored waterline stepdown and
parallel stepover using the same ball sagitta. Waterline still adds its usual
slope sublevels and parallel uses slope-aware spacing. The value must be
positive and less than the radius. It is a spacing input. Actual cusp height
also depends on the surface curvature, the handoff between the two sets of
passes and the material left by the posted program. The authored overlap,
or the pass along the boundary when there is none, remains in effect. Check
the posted result before tightening it.

## Waterline finishing: `Waterline`

Required: `surface`, `floor_z_mm`, `top_z_mm`, `bottom_z_mm`, `stepdown_mm`,
`clearance_z_mm`. Ball end mill contours at constant Z, the complement of
parallel finishing on steep walls. `floor_z_mm` is the machining base, as for
the drop-cutter operations: what the surface has below it is cut away at the
floor and the base plane stands for it, so a part on a block may be given
with the floor at the block's top (the floor `steep_and_shallow` hands to
both of its operations). No level is cut below the floor. A flat end mill's contours are the exact
offset of the part's outline above each level; a bull nose's are built the
same way in thin bands over its corner height, never closer than allowed.
Each band is grown by the largest reach of the corner in it, a few hundredths
of the corner radius more than its least; and it takes the part's outline at
its own lowest height, so on a sloping wall it also stands off by what the
wall moves over the band's height. The bands thin towards the tip, where the
reach changes fastest, and none is taller than twice `contour_error_mm`
(#46), so on a 45 degree wall that is 0.02 mm at the default (measured on a
45 degree cone with a 1 mm corner: 0.06 mm in plan with the stated mesh and
shadow errors of 0.02 mm each, the safety margin and the contour error; 0.1
to 0.14 mm with 24 bands alone). A level's time is its bands': a smaller
contour error costs more of it.

A level round a curved wall follows the mesh's facets: a short line and a
tiny arc for each, in every band, thousands of strokes a loop. Where joining
them at least halves a level's strokes, the level is grown by half of
`contour_error_mm` and its runs of short strokes are joined within the other
half (#46): the tool is never closer to the part than on the exact loops, and
at most the contour error farther. A stretch of four or more of their
vertices that lies on one arc within that half, both ways, is cut as that arc
(#23), up to half a turn; what no arc takes is cut in straight strokes. How
far an arc reaches depends on the mesh: where the facets stand further off
the wall's own circle than the error an arc may take, an arc spans a few
facets. Arcs that are not tiny (a prismatic corner's) stay arcs, and a level
of few strokes is cut on its exact loops, unmoved. The report's
`joined_levels` counts the levels joined.

Direction: `cutting_sense` is `"climb"` (the default) or `"conventional"`
milling with a clockwise spindle, round bosses and inside cavities alike. It
sets the engine's `reverse` (`True` runs every contour with the part on the
right of the travel: climb); a program that states `reverse` keeps it, and one
that states both must agree. Before #618 a program that stated neither was
conventional.

`contain_by` (#618) says what a containment holds in, for every cutting move
of the level: contours, ramps and leads. `"cutter"`, the default, keeps the
whole cutter inside; `"center"` keeps the tool centre inside, proven at the
sample spacing as the cutter is. Parallel's `"contact"` is refused here, and so
is `contain_by` with no containment. Avoid areas always keep the whole cutter
out.

`scallop_height_mm` (#618) sets the stepdown from the finish wanted on vertical
walls, in place of `stepdown_mm` (leave that 0). Levels a spacing `s` apart
leave a cusp `rc - sqrt(rc^2 - (s/2)^2)` on a vertical wall, with `rc` the
ball's radius or the bull nose's corner radius: the same formula as Parallel's
`scallop_height_mm`. Shallower slopes then get the in-between levels below.
Flat end mills are refused. The report gives `scallop_height_mm` and the
`scallop_stepdown_mm` it set.

`axial_stock_to_leave_mm` (#639) sets the floor stock apart from the walls'
(`stock_to_leave_mm` is then the walls'). Unset, it follows
`stock_to_leave_mm` and the toolpath is unchanged. The tool is offset by the
radial stock sideways and the axial stock downwards:

- A ball's level at tip height z traces the contour of the part offset by the
  radial stock at z − (axial − radial). Every part-clearance proof (contours,
  entries, links, ramps, in-between levels) runs at that height, so the cut is
  the proven path translated by the difference. A vertical wall keeps the
  radial stock, a floor the axial, and a plane at angle θ from the floor
  radial + (axial − radial)·cos θ. The level on a face (the foot level) moves
  by the same difference. A centre moved by d is at most d nearer the part, so
  with less axial than radial stock every cut still keeps the axial stock.
- Flat and bull-nose levels grow the radius and corner by the radial stock and
  lift the tip by the axial stock.
- Both stocks must lie in 0..radius, and the clearance height must clear the
  stock top by the larger. The report gives `axial_stock_to_leave_mm` when it
  differs.

That outline is the part's shadow at or above the level, the same conservative
region 3D roughing protects its layers with and
[`silhouette_region`](#a-mesh-parts-outline-enginesilhouette_region) returns: facets are
taken from the level less `surface_error_mm` and a numerical reserve
(33 × `tolerance_mm`), facets seen edge-on (vertical walls) are enclosed in a
box of 32 × `tolerance_mm` rather than dropped, and a mesh whose facets the
planar kernel cannot join is refused. The contour is offset from it by the
cutter radius, `stock_to_leave_mm`, `safety_margin_mm` and the shadow's stated
error (its `boundary_error_mm`: the mesh's `surface_error_mm` plus at most
about 80 × `tolerance_mm`, under 0.001 mm at the default tolerance); the
report's `shadow_error_mm` is the largest such error over the levels cut.
A shadow joined from many facets has notches far below the tolerance along
its outline (a round top's ring holds hundreds of reflex vertices within a
micron of its hull), and growing such a ring exactly can leave a boundary
that backtracks. Before it is grown, its outer ring is therefore replaced by
its convex hull wherever the hull lies within 0.002 mm of it (as `Flat` does):
the hull contains the shadow, so the contour only moves away from the part,
by at most that bound (it can leave that much more stock beside a nearly
round outline; it is not an error toward the part, so `shadow_error_mm` does
not include it). If a level's region
still cannot be built, the operation is refused naming that level's Z and
what to change, never with the kernel's vertex list.

A level's contour that lies wholly outside the original stock finishes
nothing: it goes round a wall that is the stock's own face, or along the top
edge of one. Every stroke of it must be further from the stock's rectangle
(exact distance) than the cutter radius plus `tolerance_mm`; for a ball whose
centre stands `dz` above the stock top, than `sqrt((r + tolerance_mm)^2 - dz^2)`
(the ball then misses the stock box in 3D). It is left out and counted in the report's
`outside_stock_loops` (#613); `omit_empty_cuts=False` keeps every contour.

A gap of the part narrower than the cutter (a slot, a notch: narrower than
twice the offset) is closed by the grown shadow, so the level passes over it
and leaves the material in it (#568). Every level measures, for each band
of the cutter (one for a flat end mill, the corner's bands for a bull
nose), the stretches of the shadow's outline farther from that band's own
contour than its offset, beyond the rounding of inside corners every cutter
keeps (the measure `Contour` uses, #545), and lists each gap once in the
report's `unreached_material`, with a `CamWarning`: a box holding it, how
wide the material in it is and its plan area (bounds, counted on a grid
whose cells each hold the test with their half diagonal), how far it
reaches beyond the clearance, and the levels it was found at. Stretches of
one gap (its two walls, or it at other levels) come within the cutter's
diameter of each other and are one entry. The toolpath does not change.

`simplify` (default on) removes contour points that are not needed within
`contour_error_mm`; `reverse` cuts the contours the other way;
`safety_margin_mm` and `stock_to_leave_mm` work as for `Parallel`.

Ball end mills cut one island at a time, top to bottom (#46). Every level is
contoured first; its contours (and the runs the in-between levels, slope or
region limits keep) are grouped into stacks: going down, a contour joins the
stack whose contour at that stack's latest level it overlaps (islands grow
downward, holes shrink), a contour overlapping none starts a stack, and one
overlapping several merges them into a new stack cut after them. The tool
finishes a stack before moving to the nearest next one. Where cutting a stack
top to bottom would make a move fail the neck, shank or holder reach check
against the live stock - typically a neighbour's uncut stock the shank would
meet - that stack is deferred and finished last, level by level; the report's
`stacks` and `stacks_level_ordered` count them. No check is relaxed to keep
an order.

Within a stack, a closed loop below a closed loop is reached without a
retract: a short link at the upper level to the nearest point of the lower
loop, a ramp down along that loop to its level, then the whole loop cut flat
from where the ramp ends, so the flat lap passes over the entire ramp again.
The ramp is never steeper than the ramp angle: the level gap over the
tangent of the angle along the loop, and where one lap is too short for
that, as many whole laps as the angle needs, each descending an equal share
(refused by name past 1000 laps). The split onto a loop vertex only ever
lengthens a ramp. Without an `entry` the angle is 3 degrees. Descending moves
use the declared plunge feed unless `RampEntry` supplies its own feed. On an
open run, a declared `min_length_mm` is the minimum travel before reversal.
The link, ramp and loop must all clear the part. Each link's maximum stock
depth over the whole swept cutter is bounded by the larger of the level gap
and the stock the finishing lap is guaranteed to meet at its arrival point,
within the operation tolerance. The planner enters the loop separately when
the live stock bounds cannot establish that limit. The report's `ramp_links` counts the linked levels.

Open runs (the parts of a contour slope or region limits keep) are linked the
same way: from the end of the run just cut to the start of the next one, at
the upper level, then down along the run at the ramp angle to half the level
gap and back to its start (more such passes where the run is too short for
the angle; no ramp at the same level), then the run cut. Where
the straight link would cross the part (the runs of one wall all run the same
way, so the next starts at the far end), the link goes back along the run just
cut, at its level, to its point nearest the next start, then straight to it.
The same proofs and stock bound apply. In a stack the next piece is the
nearest one that is ready - a piece may go before pieces it is more than two
cutter radii from (bounding boxes), unless one of them is a closed loop - so the
separate walls of one contour are cut one after the other, each top to bottom,
instead of switching walls at every level. On an in-between level under
limits, the fragments the scallop rule keeps within one run the limits allow
are cut as one piece when the gaps between them are under four cutter radii
(the gaps are inside the limits).

A ramp along an open run always reverses, so a run shorter than the declared
`min_length_mm` (the shortest span the tool may reverse a ramp on), or too
short for the angle within 1000 passes, has no ramp along itself (#392). Slope
limits near their threshold leave such runs, fractions of a millimetre long.
A link down onto one is not taken (`links_refused_short_run`); the run is
entered after a retract like any run a link cannot reach, as below.

A loop the tool is not already at - the first of a stack, a run, or a
loop a link could not reach - is entered after a retract, never by coming in
from the side into a full cut and never by plunging into material: a side
entry (a plunge beside the loop, at the nearest point `max(r/2, 1)` mm out and
on up to 4 cutter radii on either side of its tangent, then a horizontal lead
onto it) only where the stock under the ball there is at or below the level
and the whole lead meets no stock above the level - pure air; a closed loop
with no such point beside its start is sampled along its whole length and its
start moves to the first one (`moved_entries`). Otherwise the ball plunges at
the loop start to the lowest height the stock under it there is clear at (at
most the feed height, so in air) and ramps down along the loop to the level at
the ramp angle as above; an open run goes along itself to half the depth and
back to its start, at the same angle - then cuts it (`helical_entries`). An
open run too short for that ramp (see above) ramps the same way along the
level's whole contour instead: from the run's start in the cut direction,
through the run and on along the contour, then back to the start, with every
reversal on at least `min_length_mm` (`contour_ramp_entries`, also counted in
`helical_entries`). This is the ramp along "the path that comes after the
plunge" of FreeCAD's ramp entry dressup, whose back-and-forth method turns
round wherever its path ends; the run is one stretch of that contour, and the
slope or region limits that cut it out choose what is finished, not where the
tool may travel above the level. The ramp stays over the contour at or above
its level and carries the same part-clearance and machining-limit proofs as
every entry, so a region limit the contour leaves refuses it by name. Where
the stock under the ball at the run's start is at or below the level, the
plunge comes straight down in air and no ramp is needed. There is no plunge
into material: a contour too short for the ramp as well is refused, naming
the run, the level and the XY; rough or rest-rough there down to the level, or
declare the steeper angle or smaller `min_length_mm` the tool allows. If no entry exists the
operation is refused, naming the level and the XY: rough or rest-rough there
first. Where an entry reaches its level in stock more than three
`stepdown_mm` deep, or a link more than three `stepdown_mm` beyond the level
gap it descends, the report counts it (`deep_stock_entries`) and the
simulation warns: rough or rest-rough first. A rough in steps up to three
times the finishing stepdown, plus its allowance, leaves no more than that
on a slope and does not warn; a raw blank, or a gap the rough tool could not
reach, does. The `waterline`, `waterline-dense` and
`steep-and-shallow` benchmarks run on blanks roughed to 0.1 to 0.3 mm over
the part.

`ramp=True` (ramp finishing) cuts each level as one continuous descent along
its contour from the level above, instead of a flat lap and a step down; the
lowest level is then cut once more flat. Each ramp follows a contour proven
clear at its own level and stays above that level, so it cannot gouge. For
ball end mills this is what the linking above already does for every island,
so `ramp=True` changes nothing there; flat and bull-nose end mills keep it.

In-between levels: between two main levels a ball end mill's plan adds
sub-levels where the main levels are too far apart along the surface (on a
slope at contact angle t the passes of levels `stepdown_mm` apart are
`stepdown_mm / sin(t)` apart along it) and halving would lower the scallop by
more than the path tolerance `contour_error_mm` — a level is added only where
it lowers the scallop by more than the tolerance the caller already declares.
The bound is the scallop of a vertical wall at this stepdown plus the
tolerance: `scallop_mm = R - sqrt(R^2 - stepdown_mm^2/4) + contour_error_mm`
(R the ball radius; capped at R when `stepdown_mm^2/4 >= R^2`). The widest
spacing along the surface that keeps that bound is
`D = 2 sqrt(R^2 - (R - scallop_mm)^2)`; sub-levels halve their gap (depth 1,
2, ... while the spacing still exceeds the bound) and keep only the parts of
the parent contour whose greatest contact angle satisfies
`sin(t) < P / D - 1e-9`, with `P` the parent level spacing of that gap (so a
short last gap needs fewer levels), which keeps passes at most `D` apart
along the surface. An exactly vertical wall never gets a sub-level (the 1e-9
tie). Under `slope_from_deg` a part is kept only where its greatest contact
angle is at least that angle, so a sub-level whose bound `P / D - 1e-9` is at
most `sin(slope_from_deg)` keeps nothing and is not planned at all (#398): on
the steep half of `steep_and_shallow` only the shallow depths that can still
cut are contoured (the toolpath is the same; the planning time is not spent
on empty levels). The report's `scallop_levels` counts the sub-levels that cut, and
`scallop_from_deg` is the contact angle below which the bound is NOT claimed
(`asin(min(1, stepdown_mm / (2^K D)))`, K the deepest sub-level); ball end
mills only — flat and bull-nose reports have neither field. The cost: at
coarse stepdowns every wall that is not exactly vertical gets extra levels (a
70-degree flank gets depth-1 levels at the gap midpoints), so cycle and
planning time grow on drafted or curved parts; once the stepdown is fine
enough that the wall scallop's gain is under the tolerance, no sub-levels are
added and the cycle is unchanged.

Foot levels (#552), ball end mills: a level whose ball comes within the
contours' clearance (radius plus stock to leave, surface error and margin) of
an upward flat face of the surface (a floor, a plateau) has the face in its
region, so it runs round the face's outline and not round the walls standing
on it. Each flat face in `top_z_mm` .. `bottom_z_mm` that has part above it
therefore gets a main level with the ball on the face by that clearance plus
the half diagonal of the contour grid's finest cell and two 16-tolerance
guards (together under `contour_error_mm`), the least height at which every
grid cell over the face is left out: it follows the walls' feet,
the ball touching wall and face, and the sub-levels above it keep the
scallop bound down to the face. A `bottom_z_mm` on a face (at or above it,
below that height) is raised to it, since there the bottom level would only
trace the face's outline. The report's `foot_levels` counts them and
`last_level_z_mm` is the lowest level cut; a face is found as upward,
exactly horizontal triangles (the same 1e-9 slope test as the sub-levels).
Flat and bull-nose cutters are unchanged.

Depth: when the remaining stock stands no higher above `bottom_z_mm` than the
cutting length, every level is within the flutes. Where it stands higher (a
part taller than the flutes, finished from roughed stock, e.g. a mesh stock
from `StockSpec.from_mesh`), each feed move is checked instead, as for
`Parallel`: the levels run top-down, so the levels above have already left
the finished wall (plus stock to leave) beside the tool, and the neck, shank
and holder sections must stay above the committed stock under them. A part
that narrows upward (drafted walls, a cone or dome) is then finished to its
foot with a short tool; beside an undrafted wall taller than the flutes, or
from unroughed stock, the shank or holder would rub, and the first such move
is refused with a typed reach refusal naming the section and the level's Z.
The report's `reach_proof` says when this check is in force. `contour_error_mm` (0.01) bounds the contour
approximation as a *normal* (3D) distance to the surface. Z levels are computed
in parallel. `contour_method="quad_tree"` (default) scales to dense meshes;
`"support"` builds exact per-facet polygons and suits small or convex meshes.

The quad tree stops at boundary cells about 0.5 mm across (fiber contours,
#46). On each edge of such a cell where the ball's centre passes from
inside the level's offset to outside it - a fiber at the level - the
crossing is found by bracketing the distance to the part to the tolerance,
half the contour error outside the offset. The crossings are joined across
each cell as in marching squares (a cell with four uses its centre to pair
them), and a chord gets exact contour points added until each segment is
proven within `contour_error_mm` of the part (one facet's distance is
convex; a segment over several facets is halved, each half proven on its
own, up to eight pieces) and clear of it at the protected radius. Every
cell is then proven whole: what lies inside its chords is within the
contour error of the part, and what lies beyond them, past a copy moved out
by the contour error, is clear of it at the full offset, so no island or
hole is left out unless it lies within the contour error of a chord. A
level with any cell that cannot be proven is redone on cells half the size,
down to the grid's finest cells, which are traced as before. One case no
halving helps: a contour that crosses a cell's edge at the cell's corner,
since that corner is a corner of every cell it is halved into (a part set on
the middle of its stock puts its levels there). Such a level is contoured on
a grid moved by an irrational part of a cell, up to twice (#46), and the
level's report says so (`grid_moves`); only if the moved grids meet a corner
too is it halved. Convex corners
then move out to 0.85 of the contour error where both their chords stay
proven, before simplification. The report's `finest_cell_mm` is the cell
size the level was finished at. On the `waterline` and `waterline-dense`
benchmarks this plans the contours 3.6 to 3.8 times faster with the same
cycle time to within about 1%; on a 51,000-triangle dome a level takes
about an eighth of the time, with about a third of the contour points.
On a 51,200-triangle dome, contours agreed with OpenCamLib's waterline and kept
0.003 to 0.010 mm normal clearance to the true surface.

## Supplied toolpath: `SuppliedToolpath`

A toolpath planned somewhere else (another CAM system, a fork of camlib, your
own planner) run **exactly as given**, as one more operation of the job.
Exchanging a toolpath as cutter-location data, apart from the system that
planned it, is standard practice: CLDATA (ISO 4343) and APT CL files carry a
toolpath to the system that checks, simulates and posts it. Here the data is
camlib's own typed motion instead of a text format.

```python
from camlib import SuppliedToolpath, ToolpathMove
from camlib.motion import Arc, Helix, Line

moves = (
    ToolpathMove("rapid", Line((6, 6, 8), (6, 6, 5.5))),
    ToolpathMove("plunge", Line((6, 6, 5.5), (6, 6, 4)), feed_mm_min=150),
    ToolpathMove("cut", Line((6, 6, 4), (12, 6, 4)), feed_mm_min=600),
    ToolpathMove("cut", Arc((12, 6, 4), (12, 10, 4), center=(12, 8, 4), sweep_rad=math.pi), feed_mm_min=500),
    ToolpathMove("retract", Line((12, 10, 4), (12, 10, 8)), feed_mm_min=300),
)
op = SuppliedToolpath("outside", tool, moves, clearance_z_mm=8,
                      spindle_rpm=12000, coolant="flood", tool_number=7, length_register=9)
```

Required: `id`, `tool`, `motions`, `clearance_z_mm`, `spindle_rpm`, `coolant`,
`tool_number`, `length_register`; `tolerance_mm` (0.00001) and `work_offset`
(1) as for every operation. There is no operation feed: each move states its
own.

A `ToolpathMove(kind, curve, feed_mm_min=None)` is the tool tip's move in the
setup's work frame: `kind` is `"rapid"`, `"cut"`, `"plunge"`, `"lead"`,
`"link"` or `"retract"`, and `curve` a `camlib.motion.Line`, `Arc` or `Helix`
(mm; `sweep_rad` in radians, positive counter-clockwise about the plane's
normal). `ToolpathMove.from_motion(m)` takes the move of a
`camlib.motion.Motion` or of a streamed motion dictionary (`Update.motion`),
leaving its id, operation and tool behind.

**The same run.** The moves go through the stream every planned operation
uses, so everything after it is the same code: they are swept through the
stock the operations before left, and the next operation plans from what they
leave; each gets the per-move checks (holder, shank, fixtures, machine limits,
rapids and links in stock); the material check compares the stock with the
target and proves each move against it; export is refused while a finding is
not accepted; and the posted program is decoded back and compared with them.
A helix or arc the machine cannot take is refused by the post, as for a
planned move.

**Nothing is changed.** No re-linking, no smoothing, no feed substitution; a
fed retract stays fed whatever `Setup(rapid_retracts=...)` says. The moves
leave the stream with the same kind, feed and coordinates, bit for bit.

**What camlib adds:** only the travel to the first supplied point, as planned
operations travel to theirs. The operation starts where the one before ended
(or at the tool-change pose), at or above `clearance_z_mm`; from there one
vertical rapid goes to the first point's height and one horizontal rapid to
the point. Either is left out when it has no length. They are ordinary moves
of the operation and are checked like the rest. The report gives
`approach_moves` and `first_supplied_motion_id`: supplied move `i` is the
motion with that id plus `i`, which is how a finding's motion maps back to
your list.

**Refused, with the move's index** (0-based; the message reads
`supplied toolpath <id>: move <i> of <n>: ...`), before any motion:

| Rule | Why |
| --- | --- |
| The kind is one of the six above | Tapping, oriented shifts, threading and probing moves belong to cycles whose events only their own operations write |
| A rapid is a line | A controller's rapid has no arc form |
| Every move but a rapid states a positive, finite `feed_mm_min` | camlib supplies no feed. A rapid may state one (a fed traverse) or none |
| The curve is valid within `tolerance_mm`: finite coordinates within 1e6 mm, a line at least 1e-9 mm long, a circle centre in the start's plane, an arc that stays at its plane height and a helix that leaves it, a radius of at least 1e-6 mm, and an end within `tolerance_mm` of where the centre and sweep arrive | The rule for every motion in a run (the run's `SweepOptions.tolerance_mm` applies to each move as well) |
| Each move starts **exactly** where the one before ends (the same coordinates) | The stream's continuity rule. camlib does not bridge or snap a gap, however small: supply the connecting move |
| The first move starts and the last move ends at or above `clearance_z_mm`, which is above the stock top | Operations start and end at clearance; the toolpath brings its own approach and retract |
| With [machining limits](#machining-limits-avoid-areas-and-containment): every move stays out of the avoid areas below their tops, and every cutting move inside the containment | Limits apply to every operation |

Also refused: a plasma/laser beam or a probe as the tool (a beam needs its
pierce, lead and beam events, which only `ThermalCut` plans), a supplied
toolpath in a lathe setup (turning moves are checked by the turning planner
as it makes them), and a number that is not finite (in Python, before the job
is built).

**Guard rails a planner would have provided:**

- The setup must check stock contact
  (`StreamChecks(stock_contact=StockContactOptions())`), or the run is
  refused: no planner proof stands behind a supplied rapid, link, shank or
  holder.
- A cutter that is not center cutting descends only through air: a fed move
  that goes down is refused, with its index, unless the stock proves nothing
  remains above its lowest point under the whole move. camlib has no
  ramp-angle data for such cutters.
- Spindle speed, coolant, work offset, tool number and length register are
  declared on the operation and written like any other operation's.

camlib does not judge the strategy: chip load, engagement, cutting direction
and whether a cutter suits a move are the supplier's. Configure a scene
(fixtures, machine limits) and a material check against the part to have
those checked; what is not configured is listed as unchecked at export.

**Size.** There is no cap on the number of moves ([decision 12](DECISIONS.md)):
they are limited by memory (checked as the operation is built) and by the
run manifest, which holds them and is at most 4 GiB (about 150 bytes a line
move). They are streamed one at a time. The moves are part of the job's
identity: the operation's input digest and regeneration cache key cover every
coordinate, computed in one pass.

## Plasma and laser cutting: `ThermalCut`

Required: `parts` (a `PlanarRegion`: each component is a part to keep, with its
holes), `feed_mm_min`, `cut_height_mm`, and a beam tool:
`camlib.Torch(id, kerf_width=...)` or `camlib.LaserHead(id, kerf_width=...)`
(the kerf is the beam's diameter; the nozzle and body are collision geometry).
The setup's stock is the sheet (its top and thickness).

`parts` can come from [`camlib.Nest`](nesting.md), which places copies of
parts on a sheet with declared spacing, margin and rotations and proves the
layout.

```python
torch = camlib.Torch("torch", kerf_width=1.5)
cut = camlib.ThermalCut("plasma", torch, parts, feed_mm_min=2500, cut_height_mm=1.5,
                        lead_in=camlib.Lead(length_mm=2, radius_mm=3),
                        lead_out=camlib.Lead(length_mm=1, radius_mm=2),
                        overcut_mm=-0.5, pierce_delay_s=0.5, power_percent=100,
                        height_control=True, small_holes=camlib.SmallHoles(feed_percent=60),
                        tool_number=1, length_register=1)
```

- **Kerf compensation**: the beam center runs half a kerf (plus half of
  `boundary_tolerance_mm`) outside each part. `compensation="wear"` posts the
  same path with G41/G42 (G41 for the usual direction: the controller offsets
  toward the scrap, on the left of travel; G42 with `reverse=True`), turned on
  over the straight lead-in and off over the straight lead-out, so the
  operator can trim the kerf at the controller. The parts' own boundary
  error (the CAD export's `max_error_mm`, or the largest gap a DXF join
  closed) must fit the tolerance: `boundary_tolerance_mm` holds twice the
  error twice plus 16 x `tolerance_mm`, and a refusal names the error and the
  `boundary_tolerance_mm` it needs. A hole nowhere wider than the kerf path's
  width, or two parts closer than that, is refused naming the hole or parts
  and the width.
- **Kerf proof**: every kerf path, lead, link and pierce point is proven
  clear of every part (a cylinder the kerf wide, the pierce clearance for a
  pierce) before any motion is planned. A kerf path runs only half of
  `boundary_tolerance_mm` from its part along its whole length, and a lead
  ends tangent to it, so each piece of a move is decided by its distance to
  every boundary segment of the part at once, not only by bisecting it to
  that margin (#451): a full sheet of parts with many holes is decided. What
  is not proven clear is refused, naming the part and loop, the move
  (lead-in, lead-out, kerf path or pierce point), the part it meets and
  where, what the proof found (a cut into it, a pass too close to separate,
  or no decision within its work budget) and what to change.
- **Controller kerf** (`compensation="control"`, #384): for controllers that
  apply the whole kerf themselves (plasma tables whose nesting software is
  set to "in control"). The program carries the part side of the kerf path,
  the part outline beyond the boundary margin, and turns the controller's
  offset on with half the declared kerf before the straight lead-in and off
  before the straight lead-out (WinCNC: `G41 O<kerf/2>` and `G40`, each on a
  block of its own; WinCNC Users Guide, Controller 3.1, revision 3.1.04,
  pp. 138-139; ShopSabre's own plasma post for these tables writes it so).
  The side is the scrap side: G41 for outlines clockwise and holes
  counter-clockwise, G42 with `reverse=True`. A post whose controller has no
  amount word (`GCodeDialect.compensation_amount_word`) refuses it.
  - What is planned is where the beam then runs. Along the edges it is the
    same kerf path; at an outside corner, whose part side is a corner the
    controller turns itself, the beam path is the controller's intersection
    join (WinCNC: arcs and lines are offset and "a new intersection point"
    calculated, Versions Information List 3.1.01a): the two edges' kerf paths
    run on to where they meet, r / sin(θ/2) from the written corner. The arc
    join a controller could use instead (an arc of half a kerf about the
    written corner) lies inside it, and both are proven clear of every part,
    the extended corner against the neighbouring parts too. Inside corners
    are where the controller's offsets overlap and are trimmed: one place.
    A loop whose first vertex is an outside corner starts in the middle of
    the edge after it (the leads meet a straight edge).
  - The pierce is on the written path, half a kerf to the part side of the
    planned lead, and keeps `pierce_clearance_mm`; the entry move (offset
    off to on) runs straight from it to the start of the lead arc and the
    cancel move from the end of the lead-out arc to the written end, both
    checked as leads. Both leads need a straight part and an arc
    (`radius_mm > 0`), so the written lead runs tangent into the cut: where
    a controller ends its start-up at a corner differs between controllers.
  - The posted program is decoded and the controller's offset replayed from
    the written words (`camlib.controller_offset`, independent of the
    planner and the post), move by move against the plan.
  - Refused: with `common_line` (a part on both sides), `micro_joints` (the
    beam stops inside the loop), `corner_loops` (a path that crosses
    itself), `edge_starts`; leads without a straight part or an arc; a loop
    the controller cannot form from its part side: a slot or gap narrower
    than the kerf (its kerf path bridges it), an element whose part side
    its corners trim away, a kerf path that turns sharply toward the part
    or crosses itself, or a written part outline that doubles back or crosses
    itself (including a second intersection between consecutive edges); an
    outside corner whose extended join is not clear
    of the parts (an acute point near a neighbour).
- **Order**: holes before their part's outline; a part lying in another part's
  hole before that hole. Among parts at the same depth `part_order` chooses the
  next one: `"nearest"` (default: the part whose outline starts nearest to
  where the last loop started, the shortest travel), `"given"` (the order of
  `parts`, for an order planned elsewhere), or `SpreadHeat(min_distance_mm)`:
  the nearest part whose outline starts at least that far from the last one,
  so two parts cut one after the other are not neighbours and the heat is
  spread over the sheet (when every remaining part is nearer, the farthest of
  them). The distance is the shop's for the plate; none is assumed. The rules
  above are checked on the finished order whichever is chosen. The report
  lists the `order`, the least distance between consecutive parts
  (`min_part_step_mm`) and the travel with the beam off (`rapid_length_mm`).
- **Parts already cut**: a part or a hole's slug that is cut free can tilt
  between the table's slats and stand above the sheet, where the torch hits it
  on a later traverse. `avoid_cut_parts=AvoidCutParts(clearance_mm)` keeps
  every rapid between cuts that distance (from the beam centre: include the
  torch body's radius; no default) from every piece cut free earlier, going
  round them over the corners of their boxes. A hole's slug is free once the
  hole is cut and a part once its outline is, unless micro-joints hold it. The
  first leg away from a cut may leave across the slug the torch stands over,
  and may pass nearer than the clearance to the part it has just cut round,
  never across it. A rapid with no way round is refused with its end points
  (use a smaller clearance, more part spacing or another `part_order`); the
  final rapids are checked again against the freed pieces apart from the
  routing, and the report counts the `rerouted_rapids`. Not planned together
  with `common_line`.
- **Features under the kerf**: every boundary of every part is measured
  against its own kerf path, point by point. Inside corners keep the kerf's
  rounding (the circle of the kerf path's offset tangent to both edges; turns
  closer together than their roundings reach, such as a curve drawn as short
  lines, round as one corner). Any other material left is a notch, slot or
  gap narrower than the kerf, or an arm of a hole likewise, that the path
  would cross at its mouth and leave uncut: it is refused, naming the loop,
  where, the material left, the opening and the width to draw instead.
- **Direction**: outlines clockwise, holes counter-clockwise (the part on the
  right of travel, the good side of a plasma arc with clockwise swirl);
  `reverse=True` swaps both.
- **Leads**: a lead-in runs from the pierce point onto the loop, a lead-out
  from the loop into the scrap; one `Lead` describes either, read from the cut
  outward, and both lie in the scrap. The shapes are those cutting CAM offers
  (#400):
  - `Lead(length_mm, radius_mm)`: a straight part square to the edge, then a
    quarter-turn arc tangent to the cut (either may be zero). Its programs
    are what they were before the other shapes.
  - `Lead.line(length_mm, angle_deg)`: straight, at `angle_deg` to the edge's
    tangent, from 0 (in line with the edge, along its extension) to 90 (square
    to it) for a lead-in, and from 0 up to below 180 for a lead-out. A
    lead-out angle above 90 turns back into the scrap as a dogleg (for example
    120 degrees); 180 would run straight back along the cut and is refused.
    A dogleg turns back towards the loop's own lead-in. It may cross the
    lead-in's kerf, and must end in uncut skeleton (Hypertherm, *Thick metal
    cutting techniques*, white paper 807850 r2: p. 3 turns about 120 degrees
    "into the skeleton" so the molten metal "melts the tab"; p. 6 cuts the
    segment after the turn fast for the arc "to reattach to the opposite side
    of the kerf"). So, from where its kerf has left the loop's
    (`kerf / sin(angle_deg)` along it), each stretch of its centre line
    inside the lead-in's kerf must cross the lead-in's centre line exactly
    once, taking no longer over it than a crossing at that angle does
    (`kerf / sin` of the angle), and its last kerf width must lie outside the
    lead-in's kerf and the pierce crater (half a kerf and
    `pierce_clearance_mm` round the pierce). A dogleg that runs back along the
    lead-in (60 degrees in, 120 out ends on the pierce point) is refused,
    naming the loop and what to change (#486). Every lead-out shape is held
    to the same rule (#524): a square `Lead.line` back along a square lead-in,
    a `Lead.arc` half turn mirroring the lead-in's (ending on its pierce
    point), or a lead-out shortened to fit a small hole whose end lies in the
    pierce crater is refused, saying how much further it must end. The arc's
    "kerf has left the loop's" point is where its centre line is a kerf from
    the loop's tangent; a lead-out that never gets that far is held only to
    the pierce crater, over its last kerf width. In a hole whose leads the
    planner fitted to it (shortened to the hole, or pierced at its centre),
    a lead-out that still cannot end on plate has its straight part
    shortened (to 3/4, 1/2, 1/4 or 1/10: a part of the lead-out already
    proven clear) until it does; where none does, the hole is cut without
    one (Hypertherm FAQ "How can I cut better holes?": "Don't program a
    lead-out; instead, use an overburn technique ... staying on the hole
    radius"). Both are reported in `diagnostics`. The overburn is
    `overcut_mm`, never added by the planner: the report of a hole cut
    without a lead-out says whether it overburns, and where `overcut_mm` is
    0 or less, that none was cut, with the FAQ's figure ("go 0.100″ past the
    lead-in kerf, staying on the hole radius": `overcut_mm` 2.54 mm and half
    the kerf, the lead-in's kerf ending half a kerf past the loop's start)
    as the setting that adds one (#544). With cutter compensation,
    which goes off over the lead-out's straight part, a hole with no such
    lead-out is refused. A lead-out as declared
    (an outline, or a hole large enough for its leads) is refused, saying
    what to change; in a hole, `lead_out=Lead(0, 0)` programs none. An
    in-line lead-out is the
    in-line overrun along the cut. An in-line lead-in belongs at a corner (below): on a straight edge its pierce would lie on
    the kerf path, against the part, and is refused by the pierce clearance.
  - `Lead.arc(radius_mm, sweep_deg)`: a tangent arc of that sweep, more than 0
    and at most 180 degrees (beyond a half turn the arc turns back towards the
    cut).
  - `Lead.line_arc(length_mm, radius_mm, sweep_deg=90)`: a straight part
    tangent to an arc of that sweep: the lead-in runs the line, then the arc
    onto the cut. `Lead.arc_line(radius_mm, length_mm, sweep_deg=90)` is the
    same shape as a lead-out reads it, arc off the cut, then the line.
    With the default quarter turn its leads are `Lead(length_mm, radius_mm)`'s.

  Sources: Aerotech CADFusion 3.00.000 help, "Lead Moves" ("A lead move can be
  a line or it can be a circular arc": a line with its angle and length, an
  arc with the "full angle that the lead move sweeps through" and its radius);
  Autodesk Fusion, "2D Contour reference", Linking tab (Lead-In Sweep Angle,
  Horizontal Lead-In Radius, the Linear Lead-In Distance tangent to the arc
  that the controller switches compensation on over, and the lead-out alike);
  eCam, "Generic cutting module" (tangent arc, perpendicular, slant line and
  "Extension", which puts the leads at a corner). How long: Hypertherm,
  *Thick metal cutting techniques*, white paper 807850 r2, p. 8 ("as a general
  rule lead-in length should be equal to the material thickness"); its p. 3
  "dogleg" lead-out turns about 120 degrees into the skeleton, which a
  lead-out `Lead.line` accepts with angles above 90 up to below 180 (lead-ins
  stay 0 to 90). None is assumed: the lengths, radii, angles and sweeps are
  the caller's.

  - **At a corner**: an in-line lead-in that meets the loop at a corner of the
    kerf path (the arc the offset puts round a drawn outside corner, or its
    end) starts the loop where that arc ends and comes in along the next
    edge's extension, past the corner, through the scrap. With an in-line
    lead-out too, the corner's arc is not cut: the lead-out runs on along the
    previous edge's extension, and the two straight kerfs cross beyond the
    corner. Each must run at least half a kerf past where the two edges' kerf
    paths meet, so the corner is cut through, or the cut is refused naming the
    lengths needed; `overcut_mm` must be 0 there (the lead-out is the overrun),
    and wear or control compensation is refused with it (the path crosses
    itself). A rectangle started at a corner with `Lead.line(6, 0)` both ways
    cuts a square corner: lead-in along the bottom edge's extension, lead-out
    down the side edge's.
  - **Placement**: every shape is placed and proven like the plain lead: its
    kerf clear of every part and its pierce keeping `pierce_clearance_mm`, at
    the loop's start, at the start `lead_placement` chooses or at a declared
    start (`starts=`), refused by name where it is not clear. A loop starts at
    its first vertex; where the leads there would leave the scrap (a corner
    of a straight-edged hole), they move to the middle of the longest edge
    whose leads are clear, or, for an in-line lead-in, to the first of the
    loop's corners where they are (reported). In a hole too small for its leads only
    `Lead(length_mm, radius_mm)` moves its pierce to the hole's centre; a
    shape of its own is refused there, by name. A common line is entered
    straight along its line, `lead_in.length_mm` long, whatever the shape.
  - **Compensation**: `compensation="wear"` turns G41/G42 on over the lead-in's
    straight part and off over the lead-out's, so both need one (`Lead.arc`
    has none and is refused). Both `compensation="wear"` and
    `compensation="control"` refuse a dogleg lead-out (`Lead.line` with
    `angle_deg` above 90). `compensation="control"` also needs the written
    lead to run tangent into the cut: a straight part and an arc, so
    `Lead.line` is refused there; its lead arcs are cut in pieces of at most a
    quarter turn, like the loop's arcs.
  - **Overcut and overrun**: `overcut_mm` cuts on round the loop past the
    start (the loop's own path: on a straight edge, in line with it); a
    negative value starts the lead-out that far before the loop closes
    (negative overburn: Hypertherm, "Troubleshooting cut quality problems: hole
    quality", a radiused lead-in "with a very small or negative lead-out"; a
    short straight lead-in with "a small leadout (positive overburn)";
    Hypertherm FAQ "How can I cut better holes?": "Don't program a lead-out;
    instead, use an overburn technique ... staying on the hole radius").
    The beam must stop where its kerf still meets the kerf cut at the
    loop's start (its lead-in, or the start itself), so the loop is cut
    through: the plasma off command "issued before crossing the kerf",
    with the slug dropping as the arc extinguishes (Hypertherm, "Techniques
    to improve small hole cut quality on carbon steel with a CNC plasma
    system", 2001, "Kerf crossing point"). A negative overcut that stops
    further back, or before half the loop, is refused: it would leave a
    tab, and tabs are `micro_joints`. Any stop within one kerf along the
    loop always meets it. The report lists each loop cut short with its
    uncut length (`stopped_short`: part, hole, `uncut_mm`).
    `Lead.line(length_mm, 0)` as the lead-out is the straight overrun: at a
    straight edge it continues along the cut, at a corner along the previous
    edge's extension.
- **Pierce**: each pierce point keeps `pierce_clearance_mm` (default one kerf)
  beyond half a kerf from every part. In a hole too small for the leads, the
  pierce moves to the hole center (reported).
- **On the sheet**: the sheet is the setup's stock box. Every pierce point and
  every lead-in and lead-out lies on it with its kerf (half a kerf inside each
  edge, within `tolerance_mm`), so the torch is never fired beside the plate:
  a pierce needs the plate under it (Hypertherm, *Thick metal cutting
  techniques*, white paper 807850 r2, p. 8: the torch is positioned "over the
  pierce location" for its initial height sensing, and the arc must "transfer
  to the surface of the plate"). A loop whose leads would leave the sheet at
  its own start is started where they are on it and clear of the parts: the
  middle of its longest straight edge that allows it, or the next start
  `lead_placement` allows, with the lead-out measured where it leaves the
  loop after `overcut_mm` (reported in the diagnostics). A loop with no such
  start, or a start declared with `starts=` whose leads leave the sheet, is
  refused before any move, naming the loop, the point furthest out, the
  sheet's edge and by how much its kerf is past it: move the start
  (`lead_placement`), shorten the lead or use a larger sheet. Chain links and
  a common line's pierce and lead are held to the same rule. Not held to it,
  because they are meant to start or end beyond an edge: the lead-in of an
  edge start (`edge_starts`), the crop cut and the skeleton cut-up, whose
  ends the caller places. The loop's own cut is held to it too (#517): the
  kerf path runs half a kerf outside the part, so a part drawn on the
  sheet's edge would be cut there with its whole kerf off the plate, the
  beam on (a plasma arc loses its transfer, a laser cuts the table). Such a
  cut is refused before any move, naming the loop, the point furthest out,
  the sheet's edge, and how far to move the part in from it (at least the
  kerf, so the whole kerf lands on the plate), or use a larger sheet. A nest keeps this
  room and its edge margin for every part ([nesting](nesting.md)); the cut
  itself knows the stock box only, not a remnant's outline or holes.
- **Small holes** (`SmallHoles(feed_percent=60, max_diameter_mm=None,
  height_control_off=True)`): holes up to `max_diameter_mm` (default 1.5 ×
  the sheet thickness, Hypertherm's definition) are cut at the reduced feed,
  with torch height control off.
- **Heights**: `height_mode="fixed"` (default) holds one Z, the cut height above
  the sheet top: the controller handles probing, pierce height and height
  control (QtPlasmaC, lasers). `height_mode="program"` writes the moves itself:
  up to `travel_height_mm`, down to `pierce_height_mm`, beam on, `pierce_delay_s`,
  down to `cut_height_mm` at `plunge_mm_min`.
  The pierce delay is a dwell with the beam on. On a GRBL laser (M4, dynamic
  power, off while the machine stands still) the GRBL post holds the beam on
  for it at constant power (`G1 M3`, `G4`, `M4`); a post that cannot is
  refused rather than writing a dwell with the beam off.
- **Posts**: generic G-code (`M3 S`/`M5`, declared THC words), GRBL laser
  (`M4 S`, [examples/grbl_post.py](../examples/grbl_post.py)), [QtPlasmaC](qtplasmac-post.md), [Centroid CNC12
  plasma](centroid-plasma-post.md) and [WinCNC plasma](wincnc-plasma-post.md).
  Torch height control itself runs in the controller (arc voltage); posts
  only switch it on and off where the controller takes that from the
  program (QtPlasmaC `M63/M62 P2`), and leave it to the material setup on
  Centroid and WinCNC.
- **Height control**: `height_control=True` turns torch height control on after
  the lead-in and off before the lead-out of each loop.
- **Micro-joints**: `MicroJoints(width_mm, count=... or spacing_mm=...,
  holes=False)` leave uncut bridges on outlines; the beam turns off over each
  and fires again after it (no pierce clearance there). Not with wear or
  control compensation.
- `power_percent` is the laser power (posted as S).
- **Lead placement**: `lead_placement=camlib.LeadPlacement(keep_off, keep_off_distance_mm=...,
  prefer=...)` says where loops may start, and so where their leads go (a
  lead leaves a small mark where it meets the cut). `keep_off` holds the
  stretches of outline that must not carry a lead (a seen, sealed or welded
  edge), as `TracePath` lines and arcs along the drawn edges in the sheet's
  coordinates; a start stays `keep_off_distance_mm` along the outline from
  them (no default). `prefer` is `"as_drawn"` (the loop's own start, then the
  middle of its longest straight edges), `"corner"` (a corner of the loop,
  the sharpest first; on an outline the lead meets the middle of the arc the
  kerf path makes round the corner) or a direction `(dx, dy)` (the start
  furthest that way). Each loop starts at the first place, in that order,
  that is off the kept-off edges and whose leads and pierce are proven clear
  of the parts; a loop with no place off them is refused by name. The report
  counts the loops moved (`leads_moved`). For nested parts declare the edges
  on the part, `NestPart(no_lead=...)`, and pass the nest's `result.no_lead`
  as `keep_off` ([nesting](nesting.md)). Not planned together with
  `common_line`. `starts=...` declares where loops start: points on the
  parts' drawn edges, in the sheet's coordinates. A loop whose edge passes
  through one starts there, whatever else is declared, and is refused, never
  moved, when its leads are not clear there. A nest planned with
  `lead_room="at_leads"` kept room for the leads at those places only and
  gives them as `result.lead_starts`.
- **Corner loops**: `corner_loops=camlib.CornerLoops(overshoot_mm,
  min_angle_deg=..., max_angle_deg=...)` cuts a loop into the scrap at the
  parts' outside corners. A plasma arc trails the torch and a machine slows
  to turn, so a corner cut in one pass comes out rounded or undercut; with a
  loop the cut runs `overshoot_mm` straight on past the corner, turns round
  in the scrap and comes back onto the next edge the same distance before
  the corner, so both edges are cut straight through it at full feed. With
  `t` the change of direction at the corner, the loop is a circle of radius
  `overshoot_mm / tan(t / 2)` tangent to both edges, written as arcs of a
  quarter turn (a square corner: three quarter arcs of radius
  `overshoot_mm`). Corners turning by `min_angle_deg` to `max_angle_deg` get
  one; there are no defaults. Inside corners (and a hole's) get none, nor
  does the corner a loop starts at: the leads are there. Every loop is
  proven clear of every part like a lead, and a loop that is not refuses
  the cut, naming the kerf path; `Nest.for_cut` keeps room for the loops
  ([nesting](nesting.md)) and `Nest.remnant` counts what they cut. Micro-joints
  are never placed in a loop. Not planned together with `common_line` or
  wear compensation. The report counts them (`corner_loops`); their length is
  in `cut_length_mm`.
- **Corner slow-down**: `corner_slowdown=camlib.CornerSlowdown(distance_mm,
  feed_percent=..., min_angle_deg=..., height_control_off=True)` cuts from
  `distance_mm` before a corner to `distance_mm` after it at `feed_percent`
  of the feed, so the arc catches up with the torch. A corner is a change of
  direction of at least `min_angle_deg`: a sharp join (an inside corner), or
  the tight arc the kerf offset puts round a drawn outside corner. Drawn
  fillets and circles larger than that are no corners, a small hole keeps
  its `small_holes` feed, and a corner with a loop needs no slow-down and
  gets none. There are no defaults. The slow-down is posted as ordinary feed
  words. With `height_control=True` torch height control is held off over
  each slowed stretch (the arc voltage rises as the torch slows, and a
  control that follows it would dive); that is posted only by a post whose
  controller switches height control from the program (QtPlasmaC's
  `M62 P2`/`M63 P2`), and refused by the others as `height_control` is. Set
  `height_control_off=False` where the controller holds it itself (a
  velocity anti-dive). Not planned together with `common_line`. The report
  counts the slowed stretches (`corner_slowdowns`), and `feed_seconds`
  includes them at their feed. A laser's power ramp at corners is not
  offered: no post here has a controller that documents one.
- **Chain cutting**: `chain=camlib.ChainCutting(max_link_mm)` joins the
  outlines of parts cut one after the other by a straight cut through the
  scrap, from the end of one outline's lead-out to the start of the next
  one's lead-in: the beam stays on, and the next part needs no pierce and no
  pierce delay (Amada AP100US, "Chain and Bridge Cutting": one continuous cut
  for the part boundaries, holes cut on their own, a longest chain length).
  A link is cut only where it is no longer than `max_link_mm` (no default),
  its kerf is proven clear of every part like a lead and, with
  `avoid_cut_parts`, it keeps that clearance from the pieces already cut
  free; where it is not, the beam goes off and the next outline is pierced
  as before. Holes are always pierced. Parts cut one after the other, equally
  deep, whose outlines start within `max_link_mm` of each other form a
  chain: its holes are cut first, then its outlines, so every hole is still
  cut before its own outline and nested parts before the parts round them.
  Which parts follow each other is `part_order`'s. A chained outline starts
  where a link reaches it: of its corners, stroke ends and edge middles
  (less any edge `lead_placement` keeps free of leads), the one with the
  shortest clear link whose leads are clear too; `leads_moved` counts it
  when `lead_placement` is declared. Where none is reachable the outline
  starts as it otherwise would and is pierced. A link is fed at the cut's feed with height control off,
  like a lead, and posted as an ordinary feed move with the torch on. Not
  planned together with `common_line`. The report counts the links
  (`chain_links`) and their length (`chain_length_mm`, not in
  `cut_length_mm`); `pierces` and `dwell_seconds` drop accordingly.
- **Bridges between parts**: `bridges=camlib.Bridges(width_mm,
  max_length_mm=..., max_parts=...)` keeps neighbouring parts joined to each
  other by an uncut strip of the scrap between them, so small parts do not
  tilt or drop between the slats and come off the table together, to be
  broken apart afterwards (Amada AP100US, "Chain and Bridge Cutting": bridge
  size and the greatest distance between parts allowed for one). Where two
  parts at the same nesting depth have straight edges facing each other, no
  more than `max_length_mm` apart and overlapping by the bridge and a kerf
  either side, each outline's kerf path is opened over the bridge and the two
  openings are joined by two cuts across the gap. The two outlines are then
  one closed loop round both parts, cut on one pierce; the strip between the
  crossing cuts, `width_mm` wide between the kerfs' edges, is never cut. The
  nearest pairs are bridged first. A pair gets one bridge and a group is a
  tree of at most `max_parts` parts: two bridges between one pair, or a ring
  of bridged parts, would enclose a window of scrap needing a pierce of its
  own. Parts with no facing neighbour in reach keep their own outline. There
  are no defaults. The crossing cuts are proven clear of every part like any
  kerf; the group's holes are cut before its loop; with `avoid_cut_parts`
  the group comes free as one piece. Leads, micro-joints, corner treatment
  and chain cutting apply to the group's loop as to any outline. Not planned
  together with `common_line`. The report lists each bridge (`bridges`: its
  two parts, its middle and the distance it spans) and the groups
  (`bridged_groups`); `order` names every part of a group at its loop.
- **Skeleton cut-up**: `skeleton=camlib.SkeletonCutUp(max_piece_mm,
  part_clearance_mm=..., run_off_mm=..., area_mm=(x0, y0, x1, y1))` cuts
  the lace left round the parts into pieces small enough to lift off the
  table, after every part is cut and before a crop cut (Hypertherm, ProNest
  "Skeleton Cut-Up": dedicated cuts that make the skeleton easy to remove).
  The cuts are straight lines on an even grid over `area_mm` (the sheet, or
  the part of it the nest used, e.g. `NestResult.used_bounds_mm` out to the
  sheet's edges; there is no default, as the planner does not know which
  edges are the sheet's), no further apart than `max_piece_mm` each way. A
  line is cut only where it is over the lace: it stops `part_clearance_mm`
  short of every part's kerf (0: it runs into the kerf, so the piece is
  severed there), and it never runs over a hole, where there is no plate
  under the torch. Each stretch is pierced once, at its end nearer a part
  and the pierce clearance from every part, and cut straight to its other
  end; where that is the area's edge it runs `run_off_mm` past it. The short
  neck left at a pierced end that faces a part holds the piece until the
  lace is lifted. Every pierce crater and every kerf is proven clear of
  the parts like a crop cut's; height control is off over these cuts (they
  cross kerfs already cut). With `avoid_cut_parts` every part is a freed
  piece by then: the pierces and the ends of the cuts also keep that
  clearance from every part, so the lines stop that much shorter. The report counts them (`skeleton_cuts`,
  `skeleton_length_mm`); each is one of `pierces` and their length is in
  `cut_length_mm`. `Nest.remnant(..., skeleton=...)` removes the area it
  divides from the remnant ([nesting](nesting.md)).
- **Crop cut**: `crop=camlib.CropCut(((x0, y0), (x1, y1)))` (or three points
  for an L) adds a last cut that frees the usable offcut from the skeleton.
  The points are the kerf's centre line in the sheet's coordinates. The beam
  is pierced at the first point and follows them at the cut's feed and
  height, with no leads and no kerf offset. Nothing is assumed about the
  sheet's edges: put the ends on the edge, or past it by the run-off your
  shop uses (the machine's travel is checked as for any move). Its pierce
  crater and its kerf are proven clear of every part, and with
  `avoid_cut_parts` the travel to it goes round the pieces already cut. The
  report gives `crop_length_mm`; `Nest.remnant(..., crop=...)` then returns
  the offcut as a piece of its own ([nesting](nesting.md)).

Every lead and kerf path is proven not to touch any part, and every pierce
crater to stay clear of them, before any motion is produced. The simulated
sheet is cut through wherever the kerf passes. Not modeled: tipped-up parts
after they are cut free (plan travel heights accordingly) and bevel cutting.

### Common-line cutting

`common_line=camlib.CommonLine(min_length_mm=...)` cuts the shared straight
edge of two parts once instead of twice. It is off unless set.

```python
cut = camlib.ThermalCut("plasma", torch, parts, feed_mm_min=2500, cut_height_mm=1.5,
                        lead_in=camlib.Lead(length_mm=3, radius_mm=3),
                        common_line=camlib.CommonLine(min_length_mm=10), ...)
gap = cut.common_line_spacing_mm()   # place the parts this far apart
```

- **Spacing**: a common line is one cut between two parts placed a kerf apart
  (Autodesk Fabrication CAMduct, *Common Line Cutting*: the margin between
  parts is the kerf, along straight edges; Hypertherm ProNest, *Common Line
  Cutting*). In camlib the kerf path runs the applied offset (half a kerf plus
  the boundary allowance) outside every part, so the spacing is exactly twice
  that: `common_line_spacing_mm()` (the kerf plus `boundary_tolerance_mm`, plus
  twice the parts' `boundary_error_mm`). The one cut is then the ordinary
  compensated path of both parts, and the kerf proof covers both sides of it.
- **Detection is exact**: the kerf paths of the two parts must coincide, to
  the operation's `tolerance_mm`, along a complete straight edge of both, at
  least `min_length_mm` long, ending at outside corners where the two parts
  are flush (their neighbouring edges in line). That covers pairs, rows and
  rectangular grids of parts.
- **Grids**: where four parts meet, the common lines one way and the other
  cross. The shared edges that lie in one line are then one cut, from the
  group's outline on one side to its outline on the other, each shared edge
  cut once; the lines across are cut the same way and cross them. All of
  them come before the group's outline, so every part is held by the sheet
  until the outline frees the group. The report's `common_lines` lists each
  such cut once, with `pairs`: every pair of parts it separates.
- **Refused, never cut twice**: kerf paths that coincide in any other way
  (part of an edge, parts not flush, a shorter edge than `min_length_mm`,
  parts staggered so that a common line ends where only one of its two parts
  has another beyond it, a part against a hole wall, arcs), and facing edges closer than the spacing. The message names the parts
  and the spacing. Facing edges further apart are cut separately as always;
  where their kerfs overlap this is reported. With no common line at all the
  operation plans exactly as without the option, and says so in the report.
- **Order**: the holes of the parts first, then each common line, then the one
  outline of the group, so every part is held by the sheet until its last edge
  (Kinetic PrimeCut, *Common Line and Common Crop Cutting*: "Holes in the
  parts are always cut before the common lines"). The outline runs straight
  across each end of a common line as one move.
- **Pierce and lead**: each common line is pierced in the scrap on its own
  extension, `lead_in.length_mm` beyond the outline, and entered straight along
  the line (no arc); it ends on the outline without a lead-out. The pierce
  keeps `pierce_clearance_mm` from both parts and the lead is proven clear of
  them, or the operation refuses and asks for a longer lead. The outline is
  pierced and led as any outline. It crosses the
  lead-in kerf of each common line, which suits plasma and laser (PrimeCut
  advises against cuts that cross gaps for flame cutting only).
- **Kerf paths apart**: parts with common lines are offset one by one, so
  what the offset of the whole sheet proves in an ordinary job is proven here
  by exact line and arc distances: outside the declared common lines no two
  parts' kerf paths touch or cross, and none runs inside another part's
  applied offset (a curved stretch closer than the spacing is refused).
- **Leads and earlier kerfs**: in a job with common lines every pierce lies
  in uncut sheet and every lead-in and lead-out keeps a full kerf width from
  the center of every kerf cut before it, so no lead runs over an open slot;
  otherwise the operation refuses, naming the lead. Only the group's outline
  meets earlier kerfs, at the ends of its common lines.
- **Kerf side**: a common line has a part on both sides, so one of the two is
  on the poorer side of a plasma arc ("it is impossible to preserve the kerf
  side", PrimeCut) and the controller cannot trim the kerf: `compensation="wear"`
  is refused with `common_line`. So are `micro_joints`.
- **Report**: `common_lines` lists each one in cutting order (`parts`,
  `start_mm`, `end_mm`, `shared_length_mm`); `pierces` counts them, `loops` and
  `order` the closed loops (a group's outline is listed under its first part).

### Edge starts (experimental; controller support pending)

`ThermalCut(edge_starts=camlib.EdgeStarts(run_on_mm, max_lead_mm=...,
from_kerfs=False, delay_s=0))` opts into starting loops in open material.
The planner extends a straight lead to beyond the stock box by `run_on_mm`,
or, with `from_kerfs=True`, to an earlier straight kerf in this operation.
It chooses the shortest candidate within `max_lead_mm` whose lead clears
all kept parts. Loops without such a candidate use their ordinary pierce.
This option does not make a thickness beyond the torch's piercing capacity
safe to program: some loops can still need piercing.

The beam starts at cut height with a distinct `BeamStart` event, followed
by the declared `delay_s`, without a pierce-height move or pierce delay.
The report counts `edge_starts` separately from `pierces`. Before releasing
the start event, the planner checks that its position is outside the sheet
or its stock cell is completely cut through. Possible remaining material
is refused. Stock checks use conservative bounds, so a narrow kerf may
require a finer stock grid to prove it open.

References: Hypertherm, *Thick metal cutting techniques*, white paper
807850 (torch at cut height off the plate edge, motion delay, then entry);
US patent 10,195,682 (starts over previously cut paths).

The [WinCNC plasma post](wincnc-plasma-post.md) supports `BeamStart` when
the machine declares `edge_start_cut_z_mm` and program-controlled THC.
It uses WinCNC's published cut-height and native torch-on primitives,
independently decodes the sequence, and keeps ordinary pierces distinct.
Other supplied posts refuse an edge start unless they implement and check
a documented controller sequence. Issue #306 also tracks the separate
scribe work.

## Plasma and laser marking: `ThermalMark`

Lines traced on the sheet surface with the beam in the machine's marking
process, without cutting through: part numbers, bend lines, layout marks.
Required: the `parts` of the sheet (the cut's `parts`), the `paths` to mark
(`TracePath` values of `TraceLine`/`TraceArc`, as for [`Trace`](#trace--engrave-trace);
camlib has no fonts: text arrives as its strokes), and the marking values of
this machine and material. None of them has a default.

```python
torch = camlib.Torch("torch", kerf_width=1.5)
seven = camlib.TracePath((26, 92), (camlib.TraceLine((34, 92)), camlib.TraceLine((29, 80))))
mark = camlib.ThermalMark("numbers", torch, parts, (seven,), feed_mm_min=4000, mark_height_mm=2.5,
                          power_percent=100, mark_width_mm=0.8, tool_number=1, length_register=1)
cut = camlib.ThermalCut("plasma", torch, parts, ...)
setup = camlib.Setup("sheet", stock=sheet, tools=(torch,), operations=(mark, cut), ...)
```

| Parameter | Meaning |
| --- | --- |
| `feed_mm_min`, `mark_height_mm` | Marking feed, and the nozzle (or focus) height above the sheet top |
| `power_percent` | A laser's marking power (posted as S). A plasma torch fires at the current its controller's marking process sets: give 100 |
| `mark_width_mm` | The width of the marked line on this material: that width must stay inside the part |
| `edge_clearance_mm` | Extra distance kept between a mark's edge and its part's edges (default 0) |
| `allow_off_part` | Marks may lie on the scrap or cross parts (remnant labels, layout lines); default False |
| `height_mode`, `travel_height_mm` | `"fixed"` (default): one Z, the marking height (the controller owns Z). `"program"`: travel between paths at `travel_height_mm` |

What sets a mark's depth and width belongs to the machine ("You can vary the
depth and width of marks by varying torch speed, output current, and
torch-to-workpiece height": Hypertherm Powermax45 SYNC Operator Manual,
*Marking process guidelines*), so camlib takes all of it from the caller.

- **Path**: the beam centre follows each path, with no kerf compensation, one
  beam-on per path, in the order given. A marking move is a line or an XY arc
  at the marking height; its kind is `mark`.
- **Marks run before cuts**, while each part is still held by the sheet and
  has not moved (ProNest sequences scribing with its "Punch/Scribe first"
  setting): put the `ThermalMark` before the `ThermalCut`. A part with a mark
  must not have been cut: read from the stock when the operation is planned,
  no cell at or inside its outline may be cut through. Refused otherwise,
  also with `allow_off_part`.
- **On its part**: every mark's width, with `edge_clearance_mm`, is proven
  inside one part (not on the scrap, in a hole, across an edge or from one
  part to another) before any motion is produced, by the same proof as the
  containment limits. `allow_off_part=True` skips this proof, and the report
  then says `containment: "not_checked"` instead of `"proven"`.
- **Stock**: a marking move removes no material. The stock model itself
  refuses one that passes (with the beam's width, the tool's kerf) over a
  cell that is or may be cut through, or beyond the sheet: in the planned run
  and again when the posted program is replayed. The run still carries every
  marking move (kind `mark`), so an application can draw the marks.
- **Typed motion**: a path's beam is `BeamMark(power_percent)`, turned off
  with `Beam(0)`. Only `mark` moves are fed while it is on; a cutting move
  under it, a `mark` move under the cutting beam, and firing either beam
  while the other is on are all refused, in the plan and in the decoded
  program.
- **Posts**: the machine declares how it marks, or the post refuses the
  program ([Posts](posts.md): `beam_mark`). Declared: generic G-code
  (`beam_mark="power"` or `"mode"`), GRBL laser (`define_machine(...,
  beam_mark="power")`) and [QtPlasmaC](qtplasmac-post.md) (declared marking
  and cutting materials). Centroid CNC12 plasma and WinCNC plasma refuse:
  no marking method is declared for them.

A separate mechanical scribe uses its own tool assembly and the measured
`scribe_offset_mm=(dx, dy)` from the torch to its tip. Declare those same
offsets in the setup's `ToolChangeInPlace.xy_offsets_mm` and in the machine.
The scribe checks the full mark width inside the part and leaves sheet stock
intact. QtPlasmaC selects and retracts the scribe using its second tool.
[QtPlasmaC setup and controller words](qtplasmac-post.md#mechanical-scribe).

Mark depth, appearance, torch spotting and powder deposition are outside the
sheet stock model.

## Turning (lathe): a lathe `Setup`

Lathe coordinates: x is the radius from the spindle axis, z runs along it.
Programs move each tool's imaginary tip (`controlled_point="tip"`, the
default): the nose center one nose radius toward the diameter (toward the
axis outside, away from it in a bore) and toward the face it cuts toward
(-z for right-hand tools; threading inserts on their center line). That is
the point offsets touched off on a diameter and a face measure, so a finish
along a diameter is posted at that diameter. `controlled_point="nose_center"`
posts the nose center instead. The start position `initial_position_mm`
(radius, 0, z) names the controlled point: the first tool's starts there,
and each later tool's too unless the setup declares another tool change
(see [Lathe tool changes](#lathe-tool-changes)).
The part is its half-section `profile`: points `(radius, z, bulge)` from the
front face (on the axis) toward the chuck; the bulge is tan(sweep/4) of the
arc to the next point (positive: G3). A part with a hole also declares its
`bore`: the hole's half-section `(radius, z, bulge)` from the front face to
its deepest point (a drill point included). Drills and boring tools are
checked to stay inside it, on both sides of the axis.

A lathe setup is an ordinary `camlib.Setup` whose stock is a
`TurnStockSpec`, tools `TurnToolSetting`, operations the `Turn*` operations,
with its turning definition in `turning=camlib.TurningSetup(...)`. It runs,
plays back, posts and exports like any other setup: each operation is planned
when the run reaches it, every move is checked as it is planned and streamed
with the exact stock change it makes (`Simulation`, `RecordedRun`/`Player`,
`Job.post`, `Job.post_nc`, `run.export`).

```python
# Every tool value is stated: an ISO 1832 insert on an ISO 5608 holder style,
# and camlib's rectangular holder (or your holder's outline), with its body
# off the centre plane: the shank's height (25 mm below the cutting face, its
# clamp 3 mm above) and the seat's rake and inclination from the holder's
# catalogue page (-6/-6 for a typical negative P-clamp holder: check yours).
insert = camlib.TurningInsert.iso_code("CNMG120408", holder="PCLNR2525M12")  # style L: 95 degrees
holder = camlib.TurningHolder.rectangle(insert=insert, nose_radius_mm=insert.nose_radius_mm, side="outer",
                                        width_mm=25, length_mm=150, offset_mm=0, y_mm=(-25, 3))
tool = camlib.TurningTool("cnmg", insert=insert, side="outer", hand="right", holder=holder,
                          seat=camlib.TurningSeat(rake_deg=-6, inclination_deg=-6))
lathe = camlib.Setup(
    "lathe",
    stock=camlib.TurnStockSpec(z_min_mm=-60, z_max_mm=2, outer_radius_mm=20),
    tools=(camlib.TurnToolSetting(tool, number=1, offset=1),),
    # Feeds per revolution and speeds have no defaults: set them for the insert.
    operations=(camlib.TurnFace("face", "cnmg", z_mm=0, feed_mm_rev=0.15, rpm=1000),
                camlib.TurnRough("rough", "cnmg", depth_of_cut_mm=2, allowance_mm=0.3,
                                 feed_mm_rev=0.25, rpm=1000),
                camlib.TurnFinish("finish", "cnmg", feed_mm_rev=0.1, rpm=1200)),
    initial_position_mm=(30, 0, 20),
    turning=camlib.TurningSetup(
        profile=((0, 0, 0), (10, 0, 0), (10, -20, 0), (15, -20, 0), (15, -40, 0)),
        chuck_z_mm=-50, clearance_mm=2, tolerance_mm=1e-3))
job = camlib.Job("shaft", "1", (lathe,))
with job.record("lathe", rapid_mm_min=6000) as run:   # playback: Player(run)
    run.wait()
program = job.post_nc("lathe", machine=machine)        # checked NC text
```

The part must lie within the stock: a setup whose part reaches in front of
the stock's end, behind its chuck-side end, or to a radius the stock does
not have anywhere along its length is refused before any move, with the
values (`the part reaches radius 15 between z -40 and z -39.75, more than
the stock's radius 12 there`). Stock that is not a bar (sections, or what an
earlier chucking left) is compared stretch by stretch, with the setup's
`tolerance_mm`. Inside likewise: over the length of the part's `bore`, a
bore certainly smaller than the hole the stock already has there (a tube
whose hole is larger than the part's bore) is refused before any move (`the
part's bore is radius 12.5 between z -30 and z -29.75, but the stock already
has a hole of radius 14 there`): no cut fills it. Where the part is solid
on the axis, so is the stock to be (#483): a part with no `bore` has no hole
open at its front face, and a `bore` that ends on the axis in front of the
back face (a drill point, a flat or round bottom) is a blind hole, solid
behind its deepest point. A stock hole certainly open just behind the front
face, or just behind that deepest point, more than `tolerance_mm` across
where the part is solid, is refused before any move (`the part declares no
bore, so it is solid across the axis behind its front face (z 0) out to
radius 20, but the stock already has a hole of radius 5 between z -0.25 and
z 0`). Only that is certain: the one hole a setup cannot declare, one bored
from the part's other end (`turning_section(...).back_bore`, turned in the
chucking that holds this end), opens at the back face and ends behind solid
material, so stock carrying such a hole (a second chucking after the hole
was bored) is not refused for it. A `bore` whose last point is off the axis
in front of the back face does not say what lies behind that point; the
stock is not compared there (the tools' checks still treat it as closed).

A `bore` whose deepest point is on the part's back face (within the setup's
`tolerance_mm`) goes through the part: past it there is no part, so a
boring bar or a drill may run out through the back face into the stock that
is parted off (a through bore bored to `z_end_mm` at the back face). A bore
that ends in front of the back face is a blind hole, solid past its bottom.

An outside operation (`TurnFace`, `TurnRough`, `TurnFinish`) with a boring
tool (`side="inner"`) is refused by name before any move: the bar cuts only
inside a bore (`TurnBoreRough`, `TurnBoreFinish`).

### Lathe tool changes

What a lathe does at a tool change is the machine's own (a turret, a gang
plate, a quick-change tool post; whatever its tool-change macro does), so
camlib assumes none: the setup declares it in `Setup(tool_change=...)` with a
`camlib.turning.TurnToolChange`, and the machine in
`Machine(tool_change_position_mode=...)`. `job.post` and `job.post_nc` refuse
a setup and a machine that declare different changes.

The model: the carriage carries one reference point. A mounted tool's
controlled point is at that point plus the tool's
`TurnToolSetting.carriage_to_tip_mm`, a vector `(radius, z)` along the work
axes, fixed by how the tool is held. A tool change swaps that vector; the
mode says what happens to the carriage meanwhile.

| The machine at a tool change | `Setup(tool_change=...)` | The new tool's controlled point | Machine |
|---|---|---|---|
| The new tool's point arrives where every tool starts | `None` or `TurnToolChange.tip_kept()` (the default) | the start position `initial_position_mm` | `"table"`, each `ToolSetting.position_after_mm` the start position (or `"preserve_tip"`) |
| No axis moves: the T word only applies the new tool's offset, and the holder is swapped where the carriage stands (a quick-change tool post) | `TurnToolChange.carriage_kept()` | old point - old tool's `carriage_to_tip_mm` + new tool's | `"preserve_carriage"`, each `ToolSetting.carriage_to_tip_mm` |
| The same machine, the tools' offsets only in the control's offset table | `TurnToolChange.carriage_kept(tip_within_mm=(radius, z))` | somewhere within the stated bound of the old point; then the start position, by a rapid the program makes ([below](#the-carriage-kept-within-a-stated-bound)) | `"preserve_carriage"` with `tool_change_tip_within_mm=(radius, z)` |
| The carriage goes to one fixed machine position | `TurnToolChange.machine_position(radius_mm, z_mm)` | that position + the new tool's `carriage_to_tip_mm` | `"table"`, each `ToolSetting.position_after_mm` its own point (`change.tip_mm(setting)`) |

```python
change = camlib.turning.TurnToolChange.carriage_kept()
lathe = camlib.Setup(
    "lathe", stock=stock, operations=operations, initial_position_mm=(30, 0, 20),
    tools=(camlib.TurnToolSetting(turning_tool, 1, 1, carriage_to_tip_mm=(-25, -40)),
           camlib.TurnToolSetting(blade, 2, 2, carriage_to_tip_mm=(-22, -52))),
    tool_change=change, turning=turning)
```

Here the turning tool is put away with its tip at the start (radius 30,
z 20), so the carriage reference is at (55, 60) and stays there; the blade's
tip is then at (55, 60) + (-22, -52) = radius 33, z 8. Its first moves are
planned and checked from that point, against the stock, the part and the
chuck, like every other move: a blade long enough to reach the bar or the
chuck from where the carriage stands is refused before any program is
written. The posted program is read back the same way: the decoder places
the tool after each `T` word by the machine's declaration and the result is
compared with the plan and replayed on the stock.

`carriage_to_tip_mm` is yours to state. camlib never assumes it: a tool
change that reads it refuses a tool without one, by name. Its X is a radius,
whatever the control's X words are.

- With `carriage_kept` only the differences between tools matter: any
  reference point will do, as long as every tool is measured from the same
  one.
- With `machine_position` the reference is the point the stated position
  names, so that position plus a tool's `carriage_to_tip_mm` is that tool's
  controlled point in program coordinates. Where the control stores, for
  each tool, the machine position at which its tip is at the program zero,
  that tool's `carriage_to_tip_mm` is minus that value (X halved if it is a
  diameter), and `machine_position` takes the carriage's machine position at
  the change (X as a radius).

Before a tool change the program puts the old tool away with checked rapids
(outward first, then along Z): at the start position with `tip_kept` and
`carriage_kept`, and with `machine_position` at the tool's own change point
(the carriage at the stated position), so the change itself has nothing left
to move. A `machine_position` setup starts at the first tool's change point
(`initial_position_mm=change.tip_mm(first_setting)`, refused otherwise) and
ends at the last tool's. The path a tool-change macro takes on its own is
never part of the program and is not checked.

#### The carriage kept within a stated bound

`carriage_kept()` needs every tool's `carriage_to_tip_mm`: on a lathe with a
quick-change tool post that is the control's own offset table, typed a
second time and again after every touch-off. Where that second copy would
not be kept, state what does not change with a touch-off instead: one bound
for the tool post.

```python
change = camlib.turning.TurnToolChange.carriage_kept(tip_within_mm=(30, 40))
lathe = camlib.Setup(
    "lathe", stock=stock, operations=operations, initial_position_mm=(60, 0, 80),
    tools=(camlib.TurnToolSetting(turning_tool, 1, 1), camlib.TurnToolSetting(blade, 2, 2)),
    tool_change=change, turning=turning)
machine = centroid_lathe_post.define_machine(
    "Lathe", tools, tool_change_position_mode="preserve_carriage",
    tool_change_tip_within_mm=(30, 40), **declared)
```

`tip_within_mm=(radius, z)` says: no tool on this tool post has its
controlled point more than `radius` mm (along X, as a radius) or `z` mm
(along the axis) from where any other tool's is. It is a statement about
the machine, made once and generously; camlib never assumes it, never
defaults it and reads no `carriage_to_tip_mm` with it. The setup and the
machine state the same value, or posting is refused.

What follows from it, for every tool that fits the bound:

1. The old tool is put away at the start position, as with every mode.
2. After the `T` word the carriage has not moved, so the new tool's
   controlled point is somewhere in the box `start position ± (radius, z)`.
   Nothing more is known.
3. The program's next block is a rapid of X and Z to the start position
   (`T0202`, then `G0 X120 Z80` on a diameter control). The control moves
   the carriage by whatever the difference of the two offsets is.
4. From the start position on every position is exact, and the program is
   planned and checked as with the tip kept.

The swap and that rapid are checked as one region. Until the rapid ends the
new tool's point is somewhere in the box: where it is after the swap, and
on the way to the start whatever the two axes' rates are (the lathe posts'
premise for `G0`: each axis runs at its own rate, which keeps the point in
the rectangle between where it started and the start position, and that
rectangle is inside the box). camlib sweeps the new tool, its insert and its holder, over the
whole box (the hull of each convex part of the tool at the box's four
corners holds that part at every point of the box) and checks the result
like a rapid: against the stock as the old tool left it, the part, the chuck
face and, with a grip, the jaws behind it. If it is not clear the tool
change is refused before any program is written, naming the two tools, the
bound and the start position. Two things fix it: a start position further
from the work, or a smaller bound if every tool on the post is within it.
The check is a bound: a box can be refused although no tool would in fact
touch anything; a released one is clear for every tool the bound allows.

The posted program is held to the same rule when it is read back. After a
`T` word the decoder knows the point only to be in the box: the next block
must be the rapid of both axes to the start position, and anything else
there (another move, a rapid of one axis, a rapid elsewhere, the spindle)
is refused. The replay of the decoded program on the stock then checks the
box of each tool change again, from where the old tool really stopped.
When the machine also declares `tip_travel_mm`, the whole regroup region
(the box about where the previous tool stopped and the rectangle to the
start position) is checked against `tip_travel_mm` under
[the travel rule](python.md#the-travel-rule), and refused before any
program is written if any part of it reaches past a travel limit.

The start position is written at the output resolution, like every point
(#424): a start in millimetres posted in inches at 4 decimals moves by up
to 0.00127 mm along X (a diameter word) and 0.00254 mm along Z. The decoder
accepts the regroup within the machine's `tolerance_mm` of the start and
takes the point where the words put it; the read-back program is continuous
through every change (the old tool's last move, the change and the new
tool's first move all at the written point), and the replay checks each
box about the written points. So such a program is released when that box
is clear. Where the rounding takes the box into the work, the replay
refuses before any program is written, saying it checked the program as
read back, and the refusal names the setup's start position, where the
program writes it and the output resolution: give a start the output writes
exactly (on the grid of its decimals), or one further from the work.

The program's first tool is the one mounted when the program starts, with
its point at the start position: there is no tool before it and nothing to
regroup. Tools may still declare `carriage_to_tip_mm` (they are not read);
two declared offsets further apart than the bound are refused, since the
bound is then false. Without `tip_within_mm`, `carriage_kept()` is the
exact form above and nothing about it changes.

The seat's angles are the holder catalogue's, with its signs: a negative
P-clamp holder is `TurningSeat(-6, -6)`. Negative rake tilts the face up away
from the edge and negative inclination makes the nose the lowest point of the
major edge; together they back both flanks of a negative insert off the work.
The other sign of either puts a flank into the stock, and the cut is refused
as a rub.

A lathe setup's `tolerance_mm` is what every move may be into the part, the
posted program's moves included: `Job.post` reads the program back and checks
it with the same tolerance. When posting a turning setup, `PostedRun` passes
the setup's `tolerance_mm` as `setup_tolerance_mm` so arc word selection and
chord lowering are bounded by `min(machine.tolerance_mm, setup.tolerance_mm)`:
- an arc that has no consistent words within that bound is refused at posting
  (naming the arc, the setup's tolerance and the fixes), or lowered to checked
  line segments when `lowering=LoweringOptions(native_arcs=True)` is used;
- chord lowering caps `chord_tolerance_mm` to at most half that bound while
  still validating it against `machine.tolerance_mm / 2`;
- `machine.tolerance_mm` keeps its meaning for position matching, output
  comparison and other machine checks, and when `machine.tolerance_mm <=
  setup.tolerance_mm` the posted program is unchanged.

If plain word rounding at the control's decimals still pushes a move past the
setup's tolerance, the read-back check refuses it by name: use more decimals
if the controller accepts them, or raise the setup's `tolerance_mm`. A lathe
program has no Y words.

Playback seeks to any point, within a move too: the stock shown partway
through a move is the planner's move kernel on that first part of the move,
from the stock at its start (as milling and thermal runs sweep the cutter to
that fraction). The stock is the per-z radius bounds of the outside and of
the bore, plus removed rings (`state.stock()`). `Job.post` replays the
posted program on the stock with the planner's own move kernel, so a posted
move is checked exactly like a planned one.

Material check: each operation's end report carries `material`, the stock
after it compared with the part (`state.material()` for any committed
stock; `PostedProgram.material` and `run.export(...)["material"]` for the
program's final stock). Gouges are excluded per move: every insert position
is checked against the part and bore as it is made (`gouge.proof`), so a
gouge stops planning or replay. Leftover material is compared per z bin of
the stock (its radius bounds against the part's radius range over the bin,
outside and in the bore; definite or possible) and per declared face groove
(its bottom corners keep the blade's nose radii). Leftover material is
reported, not refused: a sharp inside corner keeps the nose radius, a
roughing setup its allowance.

- `TurnFace(z_mm, stepdown_mm)` divides the facing allowance into equal rough
  passes within the specified maximum depth. To reserve stock for a finishing
  pass, supply both `finish_depth_mm` and `finish_feed_mm_rev`. The final radial
  cut uses that feed and the insert withdraws axially off the finished face.
  With constant surface speed, feed per revolution maintains the declared pitch
  as the spindle reaches its RPM limit. The operation uses the setup's existing
  spindle limit throughout. See [Haas lathe G72 and G70](https://www.haascnc.com/service/codes-settings.type=gcode.machine=lathe.value=G72.html).
- `TurnRough(depth_of_cut_mm, allowance_mm, retract_mm)`: axial passes (G71
  type I; type II behind a larger front, below), each ending where the part
  plus allowance is reached, retracting
  at 45 degrees. Besides the depth-of-cut steps there is a pass at every
  diameter of the profile, so each one is left at the allowance (never up
  to a depth of cut more). A diameter's own pass runs along it and ends
  where the profile leaves it: at a shoulder, or at the start of a taper
  or of a fillet tangent to the diameter. A taper is therefore left in
  steps, each pass ending on the taper plus the nose radius and the
  allowance ("Each roughing pass is stopped before it intersects the
  programmed tool path allowing for both roughing and finishing
  allowances": Haas lathe, "G71 O.D./I.D. Stock Removal Cycle", Type I
  details, in Haas Lathe Programming Manual, Haas Factory Outlet, rev.
  12/2024, p. 32); `TurnFinish` takes the steps off.

  Behind a front larger than what follows (a barrel tapered toward the
  chuck, a hollow or a falling taper behind a collar), a pass stopped by
  the front goes on as a stock removal cycle of type II does ("after each
  pass along the Z axis, the tool will follow the path defined by PQ": the
  same manual, Type II, p. 32): at feed along the part plus allowance and
  the nose radius, over the front and down its far side to the pass's
  level, then along that level toward the chuck until the profile rises
  above it again (over which it goes the same way) or the operation's end.
  It then retracts at 45 degrees and goes out to the safe radius before
  returning to where the passes start. No rapid enters the material behind
  the front, and each pass removes at most a depth of cut there: the stretch
  above the previous pass was taken by that pass's own way down. Passes that
  meet no such front (a profile that does not get smaller toward the chuck)
  are planned exactly as before.

  How steeply the tool follows the profile down comes from its insert as
  declared (its outline and body on the centre plane): the side trailing
  the nose must stay above the part (an ISO insert's trailing edge, at 180
  degrees less the approach and included angles: 5 degrees for an 80 degree
  insert on a 95 degree holder, 52 for a 35 degree one on 93); rising, the
  side leading it. A pass goes over a front only where the tool can follow
  all of it down to the pass. Where the far side is steeper (a chamfer or
  a thread relief falling toward the chuck faster than the insert trails,
  and always a wall facing the chuck, as behind a collar), no pass goes
  over it: planning one would cut into the part. The passes stop at the
  front as type I passes do, and what lies behind it below the front's top
  is left, for a sharper insert (a finishing pass with a 35 degree one, a
  second rough), a groove or the part's other chucking. It is reported in
  `left_for_another_tool_z_mm` (#458), not with the profile outside the
  operation's stretch: another chucking does not reach a groove either.

  A dip on the way down that the insert cannot follow (a round or narrow
  groove in a taper behind the front) does not stop the pass (#463). Its
  steep wall is bridged as `TurnFinish` bridges it: from where the path
  starts falling too steeply, along the line falling at the insert's limit
  to where the dip's far wall comes back up to that line (and, mirrored,
  for a far wall rising more steeply than the leading side allows). The
  pass follows that bridge and goes on down the profile behind the dip, so
  only the dip is left; the profile under the bridge is reported in
  `left_for_another_tool_z_mm`, for a grooving tool. A bridge is made only
  over a dip: where the line comes down on a stretch that does not rise
  (a step down to a smaller diameter, a steep taper ending on one) or on
  nothing, the steep stretch is a descent the insert cannot follow, and
  the pass stops at the front as above. A pass is planned along a bridge
  only when the plain path stops it; every other pass is planned as before.
  And only when every one of its moves passes the move checks (#466): a
  pass along a bridge that the checks would refuse anywhere (behind a
  front-facing shoulder, the insert's body under its trailing side can
  meet the stock its own descent at the insert's limit left) is planned on
  the plain path instead, exactly as before #463, and what lies behind the
  rise it stops at is reported in `left_for_another_tool_z_mm`.
  The passes start from the stock in hand over the stretch, not from the
  bar it was cut from, and a pass that would leave the stock as it is (one
  stopped in front of the faced end, or over what an earlier operation
  turned down) is not made (#468). Along a pass too (#50): where material
  stands above a pass only further back, as on a stepped, cast or forged
  blank (`TurnStockSpec(sections=...)`) or behind a front an earlier
  operation turned down, the tool goes at rapid, at the pass's level, to
  a clearance in front of that material and feeds from there, where every
  check passes that rapid (else it feeds from where the passes start). So
  a near-net blank is roughed without feeding through air: measured on the
  stepped shaft from a blank 2 mm over size (`lathe-shaft-near-net`). Behind a rise no pass gets over, the
  report lists the stretches where the profile lies below the rise's top,
  each from the profile's corner where it falls to the one where it is
  back; a diameter running on at the top's own level is turned by the
  passes at that level and is not listed.
- `TurnGroove(z_from_mm, z_to_mm, bottom_radius_mm, peck_mm=None,
  overlap_mm=0.2)`: plunges of a `GrooveInsert` tool across a groove that is
  in the profile (internal grooves with a `side="inner"` tool: in the
  `bore`, plunging outward from inside the open hole, entered and left
  along the axis); `TurnPartOff(z_mm)`: the blade's +z side at the part's back
  face, plunged to the axis (the blade must be deeper than the stock radius;
  the holder is checked). A blade is held to its declared depth (#491): the
  `depth_mm` of its `GrooveInsert` (or `FaceGrooveInsert`) is how deep it
  reaches below the walls it cuts, measured from its tip at the bottom of
  each plunge to the highest stock in hand over the blade's width and in the
  stock bins touching it on both sides (for a face groove, the face in hand
  beside it; inside a bore, the bore beside it). A grooving, parting or face
  grooving operation with a plunge deeper than that is refused before any
  move, naming the depth asked and the blade's; parting off counts to the
  blade's tip, a nose radius past the axis. This holds whatever holder is
  declared: `TurningHolder.rectangle` for a blade is as wide as the blade
  and follows it down its own groove, so it bounds nothing. A rapid back
  out along the plunge it just made is
  clear by construction. A full-radius blade (`GrooveInsert` exactly two
  nose radii wide, its front one round edge) is a blade like any other: a
  round groove of its radius, `z_from_mm`..`z_to_mm` the arc's centre ±
  that radius and `bottom_radius_mm` its lowest radius, is one plunge with
  the nose on the arc. Its moves are lines, as every blade's are.
  For a wide radial groove, `alternate_plunges=True` cuts the even-numbered
  stations before removing the ribs between them. To machine the floor with
  axial passes instead, declare the installed blade's allowable radial depth
  for cuts toward +Z using `GrooveInsert(..., side_turn_depth_mm=...)` and
  set `TurnGroove(..., side_turn_feed_mm_rev=...)`. Each layer starts with a
  radial plunge at the operation's normal feed. The far wall is plunged first
  so the axial cut ends in its open kerf. Each axial pass returns at
  clearance. Both walls and the floor are checked against the declared profile.
  [Sandvik Coromant Turning Handbook, external grooving](https://www.sandvik.coromant.com/api/publications/view?fileName=C-1020-18.pdf&url=92df68b7-b8c0-494d-b290-e27f540b5885.pdf#page=24).
  With `finish_edges=True` each groove wall must meet its adjacent land
  through a chamfer or a convex radius in the part profile (bore profile
  for internal grooves). Once the channel is open, the corner on each
  side of the blade follows that edge at the plunge feed. Rounded portions
  use tangent segments on the open side, checked to half the setup
  tolerance. The full blade and holder are checked on each move.
  Each plunge (grooving and parting off) feeds from one `clearance_mm` over
  the stock in hand under the blade, where a rapid down to there from over
  the bar passes every rapid's checks (otherwise from over the bar, as
  before), and its pecks count from that stock: none is fed in air above a
  diameter an earlier operation turned (#468).
  For a reduced parting feed near the axis, supply both `center_radius_mm`
  (workpiece radius at the cutting edge) and `center_feed_mm_rev`. The latter
  must be below the main parting feed. The tool retracts along its kerf after
  the plunge and supports the existing chip-breaking pecks.
  `back_chamfer=True` uses the blade's part-facing nose to cut the straight
  chamfer at the back of the declared profile before separation. Its path
  includes the installed nose radius and is checked against the part, stock,
  blade reach and chuck.
  [Sandvik Coromant, parting off](https://www.sandvik.coromant.com/en-us/knowledge/parting-and-grooving/parting-off).

- `TurnThread(z_start_mm, z_end_mm, major_radius_mm, pitch_mm, depth_mm,
  passes=6, infeed_angle_deg=29.5, spring_passes=1)`: single-point threading
  with a `ThreadInsert` tool, spindle-synchronized passes of constant chip
  area. `infeed_angle_deg` is at most the thread's flank, half the insert's
  profile angle (30 for a 60 degree insert): radial infeed (0), flank
  infeed (the half angle) or modified flank infeed between them, which
  threading-insert makers recommend 1 to 5 degrees less than the flank
  (ISCAR, "General Thread" technical information, "Infeed Methods"). A
  steeper infeed would put every pass but the last outside the finished
  thread form, and is refused before any move, naming both angles (#490).
  A thread deeper (`depth_mm`) than the insert's tooth forms, from its tip
  to where its flanks end (`ThreadInsert` depth plus the nose), is refused
  before any move too: its crests would stand against the insert's body.
  The refusal gives both depths and, for a 60 degree insert, the form's
  depth for that pitch (external 0.61343 P, ISO 965-1 and ASME B1.1;
  internal 0.54127 P, ISO 68-1), so a depth typed as a diameter or a pitch
  too coarse for the insert shows as such (#519).
  `starts` (#54) cuts a multi-start thread: the lead is `pitch_mm` times
  the starts, and each start's passes begin one pitch further out along Z.
  A synchronized pass starts at the same spindle angle every time, so a
  start one pitch (a share of the lead) further out cuts its groove that
  share of a turn round from the last; `passes` and `spring_passes` are each
  start's, and the approach is two leads long.
  `alternate_flanks=True` (#54) steps the passes down the two flanks in
  turn, by `infeed_angle_deg` (alternating flank infeed, for coarse pitches:
  both edges of the insert wear alike; ISCAR's "Infeed Methods" lists it
  with radial, flank and modified flank). A pass at depth `d` of a thread
  `D` deep stands `(D - d) tan(infeed)` off the thread's center, on
  alternate sides, which keeps it inside the finished form; the last pass
  and the spring passes are on the center. With a radial infeed (0) there
  is no flank to alternate, and it is refused.
  `end_major_radius_mm` (#54) cuts a tapered thread: the major radius at
  `z_end_mm`, with `major_radius_mm` the major radius at `z_start_mm`.
  Every pass runs along the taper, `depth_mm` below it, and `pitch_mm`
  stays along the axis (the synchronized feed is that pitch along the
  move's own length). The taper is flatter than 45 degrees; steeper is a
  scroll thread, which this operation does not cut. The checks are the
  straight thread's, along the taper: the stock it must meet and the relief
  it is allowed are taken in 64 lengths, each at the deepest the thread is
  within it. Posting a tapered thread needs the dialect's
  `thread_taper_lead` (see [posts](posts.md)): controls read a tapered
  move's lead word differently, and camlib assumes none.
  The thread must start where the diameter starts (the passes run
  through everything before it), and its run-out (depth × tan of half the
  profile angle) must be free of shoulders. The stock keeps its crests (only
  its solid bound moves to the root). The thread must cut the work (#492):
  before any move, its deepest pass (outside, the root at `major_radius_mm
  - depth_mm`; inside, the major radius) is held against the stock in hand
  over `z_end_mm`..`z_start_mm`. A thread that meets no stock there (a
  major diameter above the turned diameter, an internal thread in a bore
  already past it) is refused, naming its major diameter, the diameter its
  deepest pass reaches and the stock's. Where it meets the stock over only
  part of its length, the report lists the stretches it does not cut in
  `thread_uncut_z_mm` (a relief groove it runs out into, a diameter turned
  below its root). With a boring-side tool
  (`side="inner"`) the thread is internal: the `bore` is its minor
  diameter, the passes cut out to `major_radius_mm`, pull out toward the
  axis and leave along it inside the crests; a blind bore needs room past
  `z_end_mm` for the run-out. The post writes `G33 Z… K<lead>` (LinuxCNC)
  or `G32 Z… F<lead>` where the dialect declares `thread_synchronized` and
  `thread_lead_word`.
- `TurnFaceGroove(inner_radius_mm, outer_radius_mm, bottom_z_mm,
  peck_mm=None, overlap_mm=0.2)`: axial plunges of a
  `FaceGrooveInsert(width_mm, depth_mm)` tool (blade pointing -z, its
  reference the inner corner) across an annular groove in the front face.
  The groove is declared on the setup, `TurningSetup(face_grooves=(FaceGroove(r_in,
  r_out, bottom_z),))`, within the flat front face; below the face the blade
  is checked to stay inside it. The stock records the ring as removed
  (`state.stock()["rings"]`; its radius bounds still count it as possible
  material, which keeps other tools' checks conservative). Each plunge
  feeds from one `clearance_mm` in front of the face in hand under the
  blade (the bar's end may have been faced off), and its pecks count from
  that face (#468).
- `TurnDrill(depth_z_mm, peck_mm=None)`: a `DrillInsert(diameter_mm,
  point_angle_deg, flute_length_mm)` tool on the axis, its tip to
  `depth_z_mm`, in full-retract pecks if set (back in to just above the last
  depth; the first peck counts from the face in hand on the axis, #468).
  The point and body stay inside the `bore`, the holder clear of the
  stock; the stock's hole (inner bounds, cone at the bottom) is updated.
  Use `peck_schedule=PeckSchedule(first_mm, decrement_mm, minimum_mm)` for
  progressively shorter pecks with a declared minimum. Both modes normally
  withdraw to clearance between pecks. If the setup's ordinary flood-on command
  supplies coolant through the drill, declare `through_tool_flood=True` and
  `chip_break_lift_mm` to withdraw by that distance between cuts. The final
  retract always clears the hole. Select these depths for the installed drill,
  material and coolant delivery. Each peck is written as checked motion.
  See the [Haas lathe G83 cycle](https://www.haascnc.com/service/codes-settings.type=gcode.machine=lathe.value=G83.html)
  and [Haas high-speed peck guidance](https://www.haascnc.com/reference-container/haas-tooling-references/PLP/High-Speed_Peck_Drilling_banner/High-Speed_Peck_Drilling.html).
  `TurnDrill.conical_spot(id, tool, face_z_mm, diameter_mm, feed_mm_rev=..., rpm=...)`
  sets the tip depth from the included point angle. The planner checks that
  depth and diameter against the drill installed in the job. This geometry
  applies to a single cone, including a spot drill. A pilot plus countersink
  requires a tool model that represents both cutting surfaces.
- **A boring bar's depth of cut** (#56): `BarDepthOfCut(((overhang_ratio,
  depth_of_cut_mm), ...))` is the bar's own model, as its maker or the shop's
  record gives it: up to each overhang, in bar diameters, the deepest cut it
  takes (ratios rising, depths not). `TurnBoreRough.for_bar(id, tool,
  z_end_mm, model, ...)` makes the roughing with its depth of cut held to
  it: `tool` is the boring tool itself, and its overhang is its round
  `TurningBar`'s length (`z_mm`) over its diameter. With no `depth_of_cut_mm`
  it cuts as deep as the model allows there; a depth given is kept, and
  refused with both numbers where it is deeper. A bar hanging out past the
  model's last overhang has no depth declared and is refused. camlib assumes
  no bar data: a long bar chatters at a depth a short one takes, and only
  the bar's own table says where.
- `TurnBoreRough(z_end_mm, depth_of_cut_mm=1.5, allowance_mm=0.2,
  retract_mm=0.5)`: inside roughing with a boring tool: axial passes opening
  the hole already there (stock bore or drilled) by at most the depth of
  cut, with a pass at every bore diameter, each from the front to where the
  bore less the allowance is reached or `z_end_mm`, retracting at 45 degrees
  toward the axis. As outside, a bore diameter's own pass ends where the
  bore leaves that diameter (a step, or the start of a taper or fillet).
  `TurnBoreFinish(z_end_mm, allowance_mm=0)`: along the
  bore from the front face to `z_end_mm` (arcs as arcs, like `TurnFinish`),
  then out at 45 degrees and along the axis, backed off the wall by
  `clearance_mm`. Where the bar has less room than that in the bore (its far
  side would meet the opposite wall: a bore just above the bar's smallest
  bore, #493), it backs off to the middle of the room it has instead (half
  the largest back-off the move checks admit for that exit and the way
  out), and the moves are checked as every move is. The operation's report
  then has `exit_back_off`: the back-off used (`back_off_mm`), the
  clearance asked (`clearance_mm`), the room found (`room_mm`) and why
  (`reason`); with the full clearance it has none. Where the insert cannot follow
  the bore (#475: a relief groove behind an internal thread, an undercut,
  any stretch that opens out toward the chuck more steeply than the insert
  trails its nose, or closes in more steeply than it leads), the path is
  bridged as `TurnFinish` bridges an outside profile (#458): the nose
  leaves the wall along the steepest line the insert follows (less the turn
  the posted words' rounding could give it, as `TurnFinish`'s, #526; a straight stretch that itself opens out at exactly that angle is bridged too, #541) and
  comes back to the bore where that line meets it, never outside the path. The angles
  are the insert's own, with its body below the cutting face taken as the
  move checks take it in a bore (its radial image). The bore under a bridge
  is left for another tool (a grooving tool) and listed in
  `left_for_another_tool_z_mm`; a bore the insert follows wholly is planned
  as before. The planner keeps the original bore path when the installed
  tool passes the move checks along it. The report includes only the portion of a relief reached
  before `z_end_mm`. Every move still passes the insert and holder checks.
- **The finishing feed from the finish wanted** (#51, #56):
  `TurnFinish.for_roughness(id, tool, peak_to_valley_um, rpm=...)` and
  `TurnBoreFinish.for_roughness(id, tool, z_end_mm, peak_to_valley_um,
  rpm=...)` make the operation with its feed worked out, and
  `camlib.turning.finishing_feed_mm_rev(nose_radius_mm, peak_to_valley_um)`
  gives the feed alone. `tool` is the `TurningTool` itself: its nose radius
  sets the feed. A round nose of radius r fed f every revolution leaves a
  row of arcs of that radius f apart, which meet in ridges
  r − sqrt(r² − (f/2)²) above their lowest points: the surface's theoretical
  peak-to-valley height, by geometry alone. The feed is that solved for f,
  2 sqrt(h (2r − h)) (for a small h, the usual sqrt(8 r h)): the largest
  feed whose ridges are no higher than asked. With a 0.8 mm nose, 3.2 µm
  gives 0.143 mm/rev and 1.6 µm gives 0.101 mm/rev. `feed_limit_mm_rev` caps
  it (an insert's chip breaker has its own range). Material, wear, vibration
  and a wiper flat are not in the rule: a measured finish is the judge, and
  this the starting feed.
- `TurnFinish(allowance_mm)`: the profile from the front face, the nose
  center a nose radius (plus allowance) outside it: rounded at convex
  corners, trimmed at concave ones. Tangent offset segments share one
  represented endpoint, so rounding at their join does not introduce a tiny
  connecting move (#242). A feature too small for the nose (a step lower
  than the nose radius plus allowance, a groove narrower than twice it, a
  fillet tighter than it) is passed over (#467): the nose center keeps to
  the boundary of where it can be (the same offsets and corner arcs, cut
  where they cross), and the stretch of the profile between the two points
  the nose touches on either side of the feature is reported in
  `left_for_another_tool_z_mm`. `TurnRough`, `TurnBoreRough` and
  `TurnBoreFinish` take the same path and report the same stretch. Only a
  profile whose own ends have no room for the nose is refused. Where the
  insert cannot follow that path (#458), it is
  bridged: where the path falls toward the chuck more steeply than the
  insert trails its nose (180 degrees less the approach and included
  angles for an ISO insert: 5 degrees for an 80 degree insert on a 95
  degree holder, 32 for a 55 degree one on 93), or rises more steeply than
  it leads, the nose centre leaves it along the line at that steepest
  angle, from where the path first becomes too steep, and comes down on
  it again where the path meets that line (the falling line from in front
  and the rising one from behind meeting where they cross). The angles
  are those `TurnRough` goes over a front with, derived from the insert
  and its body as the move checks model them: across such a line the nose
  is the insert's lowest point, so a nose centre on or above every such
  line drawn from the path keeps the whole insert out of the part. Each
  bridge is laid a little shallower than that angle (#526): the program
  states its ends to within the setup's `tolerance_mm` on each axis, which
  can turn a bridge of length L by up to asin(2 √2 tolerance / L), so it is
  planned that much shallower and its posted words never describe a steeper
  descent (or climb) than the insert follows; planned at exactly the angle,
  a bridge rounded a hair steeper was refused in the posted program's
  replay for the insert's back. With a 1 µm tolerance that is under 0.02
  degrees for a bridge 10 mm long; it leaves a little more of the profile
  under the bridge, reported as the rest. Where no such angle above the
  axis exists (a bridge no longer than 2 √2 tolerance, or an insert that
  follows less than that turn), the bridge runs parallel to the axis: its
  ends have the same radius, posted as the same word. A straight stretch
  of the path that itself falls (or climbs) at the insert's angle (below a
  right angle) counts as too steep (#541): followed, its posted words could describe a descent
  a hair steeper, which the replay refused for the insert's back just as
  #526's bridge; it is bridged from its start, shallower than itself, and
  the profile under it (a few micrometres of the stretch) is reported as
  the rest. Measured for `TurnRough`'s bridges over a groove (#463, laid at
  exactly the angle): the replay takes them, rounded so, and they are
  planned as before. That
  takes the posted words to be within the setup's tolerance, as the
  posted program's replay does where it refuses a move for the control's
  resolution ("use more decimals"). The
  bridge never passes below the path, and every move is still checked,
  with no tolerance relaxed. A groove, an undercut or a wall facing the
  chuck under a bridge is left: the report lists the profile's z ranges
  under the bridges in `left_for_another_tool_z_mm` (ascending, joined),
  for a sharper insert or a grooving tool; another chucking would not
  reach them either, so they are not in `left_for_another_setup_z_mm`.
  For an outside insert on a tilted seat, a closed relief that still holds
  stock above its target can be crossed at the land radius. The finisher
  resumes the profile at its first intersection with that axial line,
  including the wall of a following shoulder. The report names those
  intervals in `solid_reliefs_crossed_z_mm`. An already-cleared groove
  keeps the original angled path. Both paths undergo the same insert,
  holder, stock and chuck checks.
  A path the insert follows wholly is planned exactly as before.
  Arcs of that path are planned as arcs and posted as one G2/G3
  block each (G18): the profile's own arcs, offset by the nose radius (a
  fillet of radius R is followed at R - nose radius, a ball end or convex
  radius at R + nose radius), and the nose rolling round each sharp convex
  corner. The program's point (the imaginary tip) is the nose center moved
  by a fixed offset, so its arcs have the same radius and sweep. An arc move
  is checked like the chords it replaces: in pieces within a quarter of the
  setup tolerance of the arc, each piece's insert, holder and body against
  the part, the chuck and the stock left by the pieces before it, and the
  stock is bounded on both sides of the arc. These stay chords within a
  quarter of the tolerance, as lines: an arc flatter than that over its
  whole length, an arc crossing the end of the cut (the chuck clearance, or
  `z_end_mm` in a bore), and any arc followed with a grooving blade.
  Roughing passes are straight and unchanged. `compensation="wear"` (also on `TurnBoreFinish`) posts the same
  path with tool-nose radius compensation on (G42 outside, G41 inside,
  cutting toward the chuck), turned on over the straight entry and off
  over the retract, so the control applies only the wear in its offset's
  nose radius (tip direction from the offset).
  The path's exit is a feed move along X, never a rapid: one `clearance_mm`
  off the last diameter, or, where the path ends against stock that still
  stands there (the wall roughing leaves at `z_to_mm`, or at the chuck
  clearance, when the bar is well over the finished diameter), on up that
  wall to the safe radius (`clearance_mm` above the stock's outer radius),
  as one block. Only then does the tool rapid away. A finishing contour
  leaves the work in its own last block at feed, and the rapid comes after
  it: the control runs the ending (Q) block of the contour and then rapids
  back to the start position, and that block is the one whose X may pass
  the start position's (Haas lathe, "G70 Finishing Cycle" and "G71
  O.D./I.D. Stock Removal Cycle", in Haas Lathe Programming Manual, Haas
  Factory Outlet, rev. 12/2024, pp. 30-32). The feed out is checked as a
  cut (it may skim the wall); no rapid runs along the wall. Which of the
  two it is, is decided by the rapid check itself: the feed goes on to the
  safe radius exactly where a rapid from one clearance out would be refused
  for touching the stock.
- Tools: `TurningTool(id, insert=, side=, hand=, holder=, nose_radius_mm=)`,
  every value required (a missing one is refused by name; nothing stands in
  for a tool that isn't yours). Geometry is in the tool's XZ frame: x away
  from the spindle axis, z along it, drawn as an outside, right-hand tool
  cutting toward -z (camlib mirrors it for `side="inner"` and
  `hand="left"`).
  - Inserts: `InsertOutline(outline, corner, cutting, programming_point_mm)`
    for any shape (round, trigon, a real insert's back edge or wiper):
    `outline` is `turning.Outline(start_mm, segments)` of `turning.Line(to_mm)`
    and `turning.Arc(center_mm, radius_mm, start_deg, end_deg)` (closed, not
    crossing itself); `corner` is the index of the arc that is the cutting
    corner (its center the nose center, its radius the nose radius, a circle
    that must lie in the insert); `cutting` the indices of the segments that
    may cut (every other segment is checked to stay clear of the stock when
    it leads, like an insert's back); `programming_point_mm` the point offsets
    are touched off with (the imaginary tip). Constructors:
    `TurningInsert.iso(included_angle_deg=, approach_angle_deg=,
    edge_length_mm=, nose_radius_mm=)` (camlib's wedge: nose, two edges,
    straight back) and `TurningInsert.iso_code(code, approach_angle_deg= |
    holder=)` (the whole insert, every corner rounded, from an ISO 1832
    designation: shapes C, D, V, S, T, W negative, R; the approach angle from
    an ISO 5608 holder style letter). `GrooveInsert(width, depth)`,
    `FaceGrooveInsert(width, depth)`, `ThreadInsert(profile_angle, depth)`
    and `DrillInsert(diameter, point_angle, flute_length)` keep their
    parameters (their operations plan from them) and take `nose_radius_mm`.
  - Holders: `TurningHolder(outline, bar=None, y_mm=)`, an outline in the
    same frame, anywhere relative to the insert (a head ahead of it, a
    stepped head), its extent across the centre plane `y_mm=(low, high)`,
    and for a boring bar a `TurningBar(diameter_mm, axis_x_mm, z_mm,
    axis_y_mm, min_bore_diameter_mm=None)`. `min_bore_diameter_mm` is the
    minimum bore its catalogue page gives for the bar with its insert:
    where it is given, a cutting move that would leave a smaller bore
    where the nose cuts is refused, naming the bar, the bore and the
    minimum, besides the checks of the bar's shape (#593).
    `TurningHolder.rectangle(insert=, nose_radius_mm=, side=,
    width_mm=, length_mm=, offset_mm=, y_mm=)` builds camlib's rectangle:
    outside, a shank behind the insert's reach (for a grooving blade, as
    wide as the blade: it cannot show the body behind a blade, whose
    declared depth is the bound instead, #491); boring, an axial bar
    `width_mm` across, its top `offset_mm` under the nose center,
    `length_mm` out of the bore.
  - Holders from the maker's model (#110): `TurningHolder.from_model(model)`
    with a `TurningToolModel`; see [Tool bodies from a model](#tool-bodies-from-a-model).
  - The body off the centre plane (#103), required for every tool: a
    point of the tool at x out and y across the plane lies at radius
    √(x² + y²), so in a bore a thick insert's heel reaches past its
    outline. `TurningTool(..., seat=TurningSeat(rake_deg, inclination_deg),
    insert_thickness_mm=, insert_clearance_deg=, edge_deg=,
    curved_for_diameter_mm=, insert_front_clearance_deg=,
    insert_side_clearance_deg=, insert_size_tolerance_mm=)`:
    - `seat`: the holder seat's orthogonal rake and inclination (ISO 3002-1,
      about the major cutting edge), from the holder maker (ISO 5608 codes
      do not carry them; ISO 5610 gives only recommended values).
      `TurningSeat(0, 0)` for a flat seat. Not for a drill.
    - The insert's thickness below its cutting face and its normal clearance
      (its sides taper inward by thickness x tan(clearance)). From
      `TurningInsert.iso_code` they default to the code's worst case: ISO
      1832:1985 §3.6 gives the thickness symbol as the thickness in mm
      "disregarding any decimals" (T1, T3 for 1.98, 3.97 mm), so `04` is
      4.00 to 5.00 mm, plus the tolerance class's ±0.025 or ±0.13 mm
      (§3.3); the clearance letter is §3.2's (N 0, A 3, B 5, C 7, P 11,
      D 15, E 20, F 25, G 30 degrees; O must be declared). Declare the
      insert's catalogue thickness to tighten it.
    - `insert_front_clearance_deg`, `insert_side_clearance_deg`: a grooving
      blade's (`GrooveInsert`, `FaceGrooveInsert`) own clearance below its
      front edge and below its sides, e.g. 10 degrees at the front and 3 at
      the sides. ISO 1832 gives an indexable insert one normal clearance,
      so every other insert takes `insert_clearance_deg` alone (per-flank
      angles on one are refused); a grooving blade is not an ISO 1832
      shape, and its maker lists its relief per face (Kaiser Tool Company's
      THINBIT catalogue pages "O.D./I.D. Grooving Inserts" and "Parting
      Inserts" give "side clearance" and "back clearance" per insert, "both
      sides"), and a face grooving insert's two sides may differ (US
      10,780,505 B2, Sandvik: its two side clearance surfaces, "the second
      clearance angle is larger than the first"). Declared as one angle,
      such a blade must take its least, and a groove its front clears is
      refused. Give the two together, from the catalogue, instead of
      `insert_clearance_deg`: the side value is one angle for both sides or
      a pair, for a `GrooveInsert` (the side at its leading corner, toward
      -Z for a right-hand tool; the other side), for a `FaceGrooveInsert`
      (the inner side, toward the axis; the outer side). Each flank then
      recedes below the face at its own angle; the rounded corners between
      them recede at the least of the three (`insert_clearance_deg` is then
      that least: left out, or given as exactly it; another value is
      refused as a contradiction), so the checked body contains the real
      one whatever blend is ground there. Nothing is assumed: a blade
      declared with one angle is checked with that angle on every side, as
      before. A refusal names the flank whose body reaches the material
      (`the blade's front flank, 3 degrees of clearance`, `outer side
      flank`, `side flank toward -Z`). Where it matters: the front in an
      inside groove (below the centre plane it reaches √(x² + y²) toward
      the groove's bottom), the outer side of a straight face grooving
      blade at the groove's outer wall (it needs sin(2 x clearance) ≥
      thickness / wall radius), the sides of a blade on an inclined seat.
    - `edge_deg`: the major edge's direction (the rake's axis), known for
      ISO, grooving, threading and face grooving inserts; declared for a
      drawn `InsertOutline`.
    - `curved_for_diameter_mm`: a face grooving blade curved to follow the
      groove, its maker's (min, max) diameter range; every groove it cuts
      must lie in it. Without it the blade is checked as straight.
    - A drill on the axis is a solid of revolution: its outline is its exact
      section, so it takes no seat or insert body (its holder's `y_mm`
      still).

    The checks use the body's convex pieces: their XZ projection against
    material outside the tool's radius (outside turning: a point's radius
    is at least its |x|), and the radial image (z, √(x² + y²)) of their
    vertices against material beyond it (in a bore; the radius is convex, so
    exact at the vertices and never under-reporting).

    During a cutting move only the insert's cutting face (its nose and
    edges, on the centre plane) may be where stock is. Every other part of
    the tool, the insert's body below its face, the holder and the bar,
    must at every instant of the move be clear of the stock as it is at
    that instant: the stock the move found, less what the cutting face has
    swept by then (#220). Material the same move cuts later is still there
    when another part of the tool arrives first. So a part may be where
    the move found stock only while it is in the space the face has
    cleared: where the face is or has been on this move, and from there
    toward the open side (outward outside; toward the axis in a bore),
    because turning stock is a radius over z. Everything else must be out
    of the stock the move found, within `tolerance_mm`. A straight move is
    decided exactly, in closed form, with nothing sampled along it. On an
    arc piece and on a threading pass only the space under the face where
    it is at that instant counts as cleared. Refused, for example:
    - a heel ahead of or beside its cutting edge (a seat whose rake or
      inclination swings the body past the insert's clearance): "the
      insert's body below its cutting face would rub the stock";
    - a head or bar ahead of or beside the insert, lower than the uncut
      stock: "the holder would hit stock the cutting edge has not yet cut
      away", however completely the pass removes that stock afterwards;
    - a solid boring bar's head away from its cutting edge, where the hole
      is not yet open.

    Each refusal names the part and the move (`moving to r, z`: the nose
    center's end) and gives the depth in the stock as the move found it.
    A bar or shank that follows its insert through what the pass has
    already cut is admitted. The stock a move finds keeps, per z bin
    (`cell_mm`), the most material the bin can still hold, lowered over
    the part of the bin an earlier straight move's nose certainly cleared.
    The recorded removal must fit between both sides of the swept nose.
    Material above that cut still counts for holder and rapid clearance
    until an earlier cut accounts for it. For example, when inch rounding
    leaves a groove wall 0.001 mm inside a bin, the shoulder keeps its
    full height at that wall (#509).
    Where an arc or an insert's straight side ended inside a bin, a part
    of the tool beside the face there is still checked against that bin's
    material; a smaller `cell_mm` narrows it.
  - <a id="turning-insert-premises"></a>**Cutting radius and side directions.**
    The catalogue code supplies the nominal outline. The planner uses its
    nose radius to offset the path around tapers and fillets. To plan with
    a measured profile, supply its `InsertOutline` and programming point.
    X and Z touch-off locate the tool. Circles with different radii can touch
    the same two gauge lines and still cut a taper differently.
    See the [LinuxCNC lathe guide, sections 4 and 7](https://linuxcnc.org/docs/stable/html/lathe/lathe-user.html).
    Finishing in wear mode applies the controller's wear offset to the planned path.

    The size envelope below assumes fixed side directions and a fixed cutting
    radius. It covers the stated d/m measurement models. For rhombic and
    trigon inserts, the vee-block reading is a geometric assumption. Rotating
    a side about a corner changes clearance at the far end. The model only
    bounds parallel side displacements. On a round insert, varying the diameter
    changes the cutting radius by half that amount. camlib supports a declared
    round outline and refuses a nonzero size tolerance on it. Verification
    across a range of nose radii or corner angles remains open in
    [#336](https://github.com/stevecad/camlib/issues/336).
  - **Straight taper with a round insert.** For a straight XZ finishing move
    with tool compensation calculated by camlib, `CompiledSetup.taper_section` bounds the
    cutting edge's radial reach at a drawing station. Supply the measured
    radius limits and a chunk from the checked post. The compiled setup
    supplies the programmed datum, tool and drawing.

    ```python
    section = setup.taper_section(
        chunk, motion_index=i, profile_segment=1,  # zero-based indices
        nose_radius_range_mm=(3.9, 4.1), z_mm=-20,
    )
    low, high = section["radial_error_mm"]
    ```

    A negative error means a smaller radius than drawn. On an outside
    taper that is overcut, while in a bore it means material left. The
    interval includes posting roundoff present in the decoded coordinates.
    It covers the flank of this move at the requested Z. Stock already
    absent, neighbouring cuts, body contact and controller wear require
    separate checks. This diagnostic does not authorize export.

    For slope `q = ΔX/ΔZ`, the circle tangent to the line reaches
    `r sqrt(1+q²)` radially from its centre line at fixed Z. Tip programming
    translates that centre line in both X and Z with the same radius r.
    The resulting flank radius is affine in r. camlib evaluates it using
    outward-rounded intervals and checks that all tangent points occur
    within the programmed move. Facing moves, end caps, arcs, noncircular
    inserts and sweeps reaching the spindle axis are outside this query.
  - The insert's in-plane size tolerance (#113). An insert is not exactly
    its nominal size: its ISO 1832 tolerance class (the code's third
    letter) bounds its inscribed circle d and its corner dimension m, as
    well as its thickness. `TurningInsert.iso_code` reads the class and
    the tool is then checked as **the largest insert the tolerance allows,
    relative to its measured nose**; `insert_size_tolerance_mm=(d, m)` on
    the `TurningTool` (or `size_tolerance_mm=` on `iso_code`) states the ±
    tolerances instead (the insert maker's values; `(0, 0)` for an insert
    measured to be exactly its outline).
    - What d and m are (ISO 1832:2017, 5.3, figures 1 and 2): d is the
      diameter of the inscribed circle; m, for an insert with an odd number
      of sides (triangle), is the distance from a corner's tip to the side
      opposite it, and for an even number of sides (square, rhombic, the
      80 degree hexagon W) the distance along the corner's bisector from
      the inscribed circle to the corner's tip. The class does not
      tolerance the corner radius or the corner angles: the nose radius is
      the tool's declared value, and the sides keep their directions.
    - The values (ISO 1832:2017 tables 3, 4 and 5, ± mm on d / m):
      classes A 0.025 / 0.005, F 0.013 / 0.005, C 0.025 / 0.013,
      H 0.013 / 0.013, E and G 0.025 / 0.025; J, K, L: d by size, m 0.005,
      0.013, 0.025; M and N: d and m by size; U: d and m by size. By
      inscribed circle, for shapes S, T, C, W (table 4; d for J to N, d
      for U, m for M and N, m for U): 4.76 to 10 mm 0.05, 0.08, 0.08,
      0.13; 12.7 mm 0.08, 0.13, 0.13, 0.2; 15.875 and 19.05 mm 0.1, 0.18,
      0.15, 0.27; 25.4 mm 0.13, 0.25, 0.18, 0.38; 31.75 mm 0.15, 0.25,
      0.2, 0.38. For classes M and N of shape D (table 5; d, m): 5.56 to
      9.525 mm 0.05, 0.11; 12.7 mm 0.08, 0.15; 15.875 and 19.05 mm 0.1,
      0.18; of shape V: 6.35 to 9.525 mm 0.05, 0.16; 12.7 mm 0.08, 0.25.
      Where the standard gives no value (D and V in classes J, K, L and U;
      a size not in its table), the code is refused, naming
      `size_tolerance_mm`: camlib does not guess one.
    - Why the tolerance is not a growth of the outline. The tool is
      measured at its nose (presetting, touch-off): the program moves the
      nose's imaginary tip (or its centre, `controlled_point`), and the
      operator's offsets put the real nose there whatever the insert's
      size. The seat locates the insert by its flanks, so the two cutting
      edges at the nose keep their lines. Relative to the measured nose,
      the nose arc and the two edge lines are therefore fixed, and a
      larger insert reaches farther back along those lines: only the far
      sides and far corners move. The cut (the nose, the edges, the
      material they remove, the posted program) is the same as without the
      tolerance; a finishing pass with the edge along the profile is
      accepted as before.
    - How m is measured, and what that leaves open. ISO 1832's figures
      draw an insert of perfect form, whose inscribed circle touches every
      side. ISO 883:1985 annex B (triangular and square inserts) gives the
      method: a triangular insert lies on a surface plate on the side
      opposite the corner, and a dial gauge reads the corner's tip (B.1);
      a square insert rests in a 90 degree vee-block on the two sides of
      the corner opposite, and the dial gauge, zeroed on a precision roller
      of the nominal d lying in the same vee, reads the corner's tip
      (B.2). For rhombic and hexagonal inserts no such annex was read. On
      a real insert, then, figure 2's circle can be the insert's own
      largest circle or a nominal roller against the two opposite sides,
      and the two give different bounds. The envelope must never be
      smaller than the real insert, so it is the **union of every
      reading**, for every shape; it may be tightened only with a source
      that settles the measurement for the shape in question.
    - The envelope (derivation and tests in `src/turning/size.rs`). With u
      the nose's bisector into the insert, ε its corner angle, a = n·u for
      a far side of outward normal n and c = b·u for a far corner of
      bisector b, three readings are taken:
      - (A) Size: a true-to-form insert of inscribed circle d ± Δd is the
        nominal one scaled about the point where the edge lines meet, so
        the side moves out Δd (a / sin(ε/2) + 1)/2 (Δd for a rhombic or
        square insert's far sides, whose distance from the edge lines is
        d; 1.5 Δd for a triangle's). The scaled inserts are nested: their
        union is the largest.
      - (B) m from the insert's own inscribed circle (for the triangle:
        from the opposite side, exactly ISO 883 B.1). The nose is a corner
        m checks and is where the tool is measured, so a nose standing Δm
        farther from its datum puts the insert's body Δm farther back.
        Even number of sides (the far sides tangent to the circle): the
        side moves out up to |a| Δm + (1 + a) Δd/2, and a far corner like
        the nose has its tip up to (|c| + 1) Δm + (1 + c) Δd/2 beyond
        nominal (never beyond the sharp corner of its sides). Triangle:
        the far side moves out up to Δm, and each far corner's tip,
        measured from the fixed edge line opposite it, up to Δm.
      - (C) m by vee-block and roller (ISO 883 B.2; applied to rhombic and
        hexagonal inserts by analogy, a vee of the opposite corner's
        angle). Each far side has its own displacement (a rhombic insert's
        two widths need not be equal: d moves a far side, and m at the
        corners moves it further). The inscribed circle is at least
        d - Δd, and at every corner like the nose the dial reads within
        ±Δm: the corner's tip less the roller's top, each moving with the
        two sides it touches. These conditions are linear in the
        displacements, and the largest displacement of each side and tip
        is found exactly. For a rhombic or square insert: one far side up
        to 2 Δm sin(ε/2) + Δd out (the other Δd in), the far corner's tip
        up to Δm.
      - The union: each far side is moved out by the largest of the three;
        far corners unlike the nose keep their rounding between the moved
        sides; a far corner like the nose is the sharp corner of its moved
        sides cut off square at the farthest its tip can be under any
        reading (m locates the tip, not the corner's form). For a CNMG1204
        of class M (d ±0.08, m ±0.13): far sides (A) 0.08, (B) 0.149, (C)
        0.247 mm, so 0.247; the far 80 degree corner's tip (A) 0.124, (B)
        0.34, (C) 0.13 mm, so 0.34. The tests sample inserts admissible
        under each reading, built from the shape's angles and the
        definitions above alone, and compare: every one lies inside the
        envelope, and each far side and checked corner of the envelope is
        reached by one.
      - Not bounded by d and m, and so assumed: the sides keep their
        directions (the class does not tolerance the corner angles; a side
        that tilts about an obtuse corner of a rhombic insert, which m
        does not check, has no bound from the designation), and the
        corner radius is the code's.
    - What uses it. The insert's body (its taper, thickness and seat as
      above) is built on the envelope and checked against the part, the
      bore, the chuck and the stock; a refusal that the nominal insert
      would not have caused says so and names the tolerance. An insert at
      the small end of its tolerance has its far corner nearer the nose:
      the bands the far sides and corners can lie in, between the least
      and the largest insert, must be clear of the stock where they lead
      (the depth of cut must end short of where the least insert's cutting
      edge ends). The stock model follows: material is certainly cut only
      by what every insert of the tolerance has (the nose, and the two
      edges at it as far as the least insert's reach), and may be cut
      wherever the largest insert's sides sweep.
    - Covered: outlines of the ISO form (straight sides each tangent to
      the inscribed circle, rounded corners) with three, four or six
      sides: C, D, V, S, T and W from `iso_code`, and a drawn
      `InsertOutline` of that form (the 75 and 86 degree rhombic E and M,
      the hexagon H) with a declared tolerance. Not covered, and refused
      by name when a tolerance is declared for them: the pentagon (P) and
      the octagon (O), outlines with a side that is not tangent to the
      inscribed circle (parallelograms A, B, K, rectangles L, wiper edges,
      `TurningInsert.iso`'s wedge), and round inserts (R): a round
      insert's d is its nose diameter, so its tolerance is a nose radius
      error, which changes the cut itself and is not a matter of the far
      side of the body; `iso_code` gives a round insert no size tolerance.
      A drawn outline, a grooving, face grooving or threading blade and a
      drill have no class: they are checked as declared, so state the
      largest outline (width, diameter) the tool can have.
    - Sources: the tolerance tables and the figures defining m, ISO
      1832:2017 5.3 as shown in the standard's public preview
      (standards.iteh.ai, "ISO 1832:2017" sample; the ISO 1832:1991
      preview, 4.3, gives the same values, without shape V); the method
      of measuring m, ISO 883:1985 annex B with its figures 2 and 3, as
      shown in that standard's public preview (standards.iteh.ai, "ISO
      883:1985" sample); the same
      class table and class M values by shape and inscribed circle in
      Mitsubishi Materials' technical information "3. Symbol for
      Tolerance Class" (turning insert identification); the same class
      table in Kyocera's general catalogue, section B "Turning Indexable
      Inserts Identification System".
  - Solid (one-piece) boring bars (#114): a solid carbide boring bar, a
    brazed tool or a ground HSS bar has no insert and no seat; its tip is
    ground into the end of a round bar. Declared as an insert body (a prism
    of the head's outline as deep as the head, clearance 0) it is sound but
    keeps its full-width corners at full depth, and is refused in the small
    bores these tools are made for. Declare the head instead:
    `TurningTool(id, insert=InsertOutline(...), side="inner", hand=,
    holder=, solid_bar=SolidBarHead(diameter_mm=, axis_x_mm=, axis_y_mm=,
    clearance_deg=, min_bore_diameter_mm=, max_bore_depth_mm=))`, with no
    seat and no insert thickness or clearance. `insert` is the head's
    outline at its cutting face (convex: the head only; its nose arc, the
    side and end cutting edges in `cutting`), and the holder is what lies
    behind the head (the plain bar as a `TurningBar`, the sleeve as the
    outline).
    - The body below the cutting face is the cylinder of `diameter_mm`
      about the axis (`axis_x_mm` in the outline's frame, `axis_y_mm`
      across the centre plane, the cutting face at 0), cut by the cutting
      face and by the ground face below each segment of the outline, which
      recedes under the face at that segment's `clearance_deg` (each angle
      declares that the whole head lies behind that plane; a rounded
      corner's angle applies to every tangent plane of the corner, so it
      must be at most that of the two straight sides it joins, or 0, and
      anything else is refused). It is
      convex, so the checks above apply unchanged. They need vertices, so
      the cylinder is checked as the prism of a polygon circumscribed about
      its circle in 2 degree steps (every side tangent, the corners
      1 / cos 1° = 1.00015 radii out: it contains the cylinder and stands
      at most 0.000076 x the diameter outside it), like the round bar of a
      holder and the nose arcs of every insert.
    - Catalogue values (KYOCERA, "EZ Bar: Series for Small Internal
      Machining" catalogue, 2022: p. 12 "EZ Bar Dimensions" tabulates DMIN,
      DCON, H, LF, LU, WF, WF2 and RE per bar, e.g. EZBR 055050ST-008H:
      5.5, 5.0, 4.80, 58.2, 25.0, 2.44, 0.33, 0.08 mm; p. 8 "Bar
      Tolerances" gives the offset (WF), the cutting edge height (Y, e.g.
      "+0.06 / 0 mm") and "Min. Bore Dia.: Same as Shank Dia." for the HP
      bars, "Different from Shank Dia." for the ST bars):

      | Catalogue | Declared as |
      |---|---|
      | Minimum bore diameter (DMIN) | `min_bore_diameter_mm` |
      | Usable length, maximum bore depth (LU) | `max_bore_depth_mm`, from the head's front end |
      | Offset from the bar's centreline to the cutting edge (WF, f) | `axis_x_mm` = the edge's x in the outline + WF |
      | Cutting edge height above the bar's centre (Y) | `axis_y_mm` = -Y (its tolerance's worst case) |
      | Shank diameter (DCON) | the holder's `TurningBar`; `diameter_mm` where the head keeps the bar's surface |
      | Corner radius (RE) | the outline's corner arc |

      The tables give neither the head's outline nor the clearance angles
      of its ground faces (the drawings show them, e.g. a 5 degree end
      cutting edge angle): they are declared, from the tool's drawing or by
      measuring. An angle that is not known is declared 0, and a head whose
      section is not known is declared as the catalogue's promise itself:
      `diameter_mm` = DMIN, the axis DMIN / 2 from the cutting edge at the
      cutting face's height, every clearance 0 (the head enters a bore of
      DMIN with its edge on the wall, so it lies in that cylinder). Both
      contain the real head.
    - The catalogue's premises are held besides the geometry: a cutting
      move that leaves a bore below `min_bore_diameter_mm` where the corner
      cuts, and any move with the head's front end more than
      `max_bore_depth_mm` behind the front of the stock, are refused. A
      declaration that contradicts itself is refused too: an outline that
      reaches off the bar's section at the cutting face, and a minimum
      bore the declared head cannot enter with its edge on the wall (the
      message gives the least bore it does enter). A body point `a` behind
      the edge and `y` below the face enters a bore of diameter
      (a² + y²) / a, so a face receding at the angle α clears the bore's
      curvature only down to (bore radius) x sin 2α below the face: the
      rest must be the bar's own round or a steeper face.
    - The polygon stands outside the true cylinder by up to 0.000076 x its
      diameter: a head declared exactly tangent to the bore it cuts (no
      relief, the edge on the bar's surface, a bore of the bar's own
      diameter) is planned only with a `tolerance_mm` of at least that.
    - Boring only (`TurnBoreRough`, `TurnBoreFinish`, and any operation
      that takes a boring tool with an `InsertOutline`): solid grooving,
      face grooving and threading bars are refused as solid heads; declare
      such a blade as a `GrooveInsert`, `FaceGrooveInsert` or `ThreadInsert`
      with its insert body.
  - ISO values: shapes and corner angles from ISO 1832:1991 section 4.1
    table 1; size codes (inscribed circle per shape) and corner radius codes
    from the Sumitomo Electric Hardmetal general catalog, section B
    "Indexable Insert Identification Code", tables 5 and 7, p. B3, which
    reproduce ISO 1832's designations (edge length from the inscribed circle
    by each shape's geometry, matching the tabulated lengths); holder styles
    (cutting edge angle) from ISO 5608:1995 section 4.3 table 3. Round
    sizes 12 and 25 each name two diameters and are refused (give an
    outline).
- Checks on every move: the swept insert body against the part (a
  tolerance of touching allowed), so a move along a profile the insert's
  trailing edge cannot follow is refused (roughing and finishing plan no
  such move: they go over or bridge it, and report what they leave); drills and boring tools inside the `bore` on both sides of the
  axis; the holder (outline and bar, swept like the insert, in convex
  pieces when it is not convex) against the part, its bore and the stock
  left after the move; non-cutting insert segments that lead against the
  stock; rapids
  against the stock (inside tools: within the hole the stock certainly has
  open); nothing past the chuck face. The turning stock (outer and inner
  radius bounds per z bin) is updated by each cut and returned.
- Speeds and feeds: each operation runs at `rpm` (G97), or at constant
  surface speed with `surface_speed_m_min` (G96) and `rpm` as its spindle
  limit (G50). Feeds are per minute (`feed_mm_rev × rpm`) unless the job sets
  `feed_per_rev=True` (G95), which constant surface speed needs. Each feed
  move then carries the per-revolution feed times the highest spindle speed
  along it (the move's least radius), which the program validator
  recomputes. Threading and drilling run at a fixed rpm.

#### Tool bodies from a model

A grooving blade's carrier, a modified boring bar, a holder with a clamp or
a coolant block that sticks out: no outline or code describes them, and
their maker's 3D model is the body to check. `TurningToolModel` is that
body; the tool takes it as its holder (`TurningHolder.from_model(model)`),
and every check that used the holder outline's body (against the part, its
bore, the chuck and the stock left after each cut) uses the model's.

```python
import camlib
from camlib.cadquery import step_solids, tool_body_from_step

# Which solids of the file are the insert? (order of step_solids(path))
model = tool_body_from_step(
    "holder.step",
    max_error_mm=0.005,
    placement=camlib.TurningModelPlacement(
        nose_center_mm=(100, 50, 20),   # the model point of the nose centre
        x_axis=(0, -1, 0),              # the lathe's +X in the model
        z_axis=(1, 0, 0),               # the lathe's +Z in the model
    ),
    axial_resolution_mm=0.25,
    insert_solids=(2,),
    corner_region_mm=1.0,
    position_tolerance_mm=0.02,
    nose_radius_tolerance_mm=0.02,
    edge_angle_tolerance_deg=0.25,
)
tool = camlib.TurningTool("groove2", insert=camlib.GrooveInsert(2, 22), nose_radius_mm=0.2,
                          side="outer", hand="right",
                          holder=camlib.TurningHolder.from_model(model),
                          seat=camlib.TurningSeat(0, 0), insert_thickness_mm=3,
                          insert_clearance_deg=7)
tool.validate()   # the meshes, the placement and the insert cross-check
```

- **The engine takes a mesh, never STEP.** `TurningToolModel(body=,
  placement=, axial_resolution_mm=, insert_check=)`: `body` is a
  `SurfaceMesh` (the input type of parts) in the model's own coordinates.
  `camlib.cadquery.tool_body_from_step` (and `tool_body_from_shape` for
  CadQuery solids) reads the file with CadQuery/OpenCascade and tessellates
  each solid within `max_error_mm`; a mesh from any other kernel works the
  same way.
- **What the model is.** `body` is the tool away from the cut: holder, bar,
  shim, clamp, coolant block, without the insert. The insert stays the
  declared one (ISO code, outline or blade, with its thickness, clearance
  and seat): its exact outline is what cuts, and a mesh known only to its
  error cannot certify a contact at the cutting edge more closely than that
  error. Before any move, its body enclosure must exclude the declared
  insert's nose centre on the cutting face. A complete insert fused into
  the body is refused by name: split it in CAD and name its solids in
  `insert_solids`. This is an enclosure conflict, not automatic recognition
  or subtraction of CAD features; for a separate body check its placement
  or refine `axial_resolution_mm`. The ordinary stock check still refuses
  other non-cutting body contact.
- **Placing a model.** A maker's model has its origin and axes anywhere, so
  the placement is declared and nothing is assumed or fitted:
  `TurningModelPlacement(nose_center_mm=, x_axis=, z_axis=)` gives the
  model point that is the nose centre on the cutting face (a drill: its tip
  on the axis) and the model's unit directions of the lathe's +X (radial,
  away from the spindle axis on the tool's side) and +Z, as the tool is
  mounted. Y completes the right-handed frame (Y = Z x X): the cutting face
  looks toward +Y. A frame given at the theoretical tip (the sharp corner
  the offsets are touched off with) is one nose radius from the nose centre
  along X and along Z. A left-hand or boring tool is placed as it really
  sits: no mirroring is applied to a model.
- **The cross-check.** A model placed wrongly is checked in the wrong
  place. Where the model has the insert (`insert_solids`, or
  `TurningModelInsertCheck(insert=mesh, ...)`), its cutting corner must
  agree with the declared insert's body, both measured the same way within
  `corner_region_mm` of the nose centre along X and Z (at least two nose
  radii; small enough that only the insert is in it), on the declared
  insert's cutting face as its seat tilts it (so the model must be drawn
  on its seat, and the comparison does not depend on the insert's thickness
  or clearance below the face):
  - the nose radius, from three supports across the nose arc, within
    `nose_radius_tolerance_mm`;
  - the direction of each straight edge at the corner, from the model's
    reach across the edge at two stations along it, within
    `edge_angle_tolerance_deg`;
  - the position of the corner, from its reach in every direction in which
    the declared corner is outermost, along the cutting face and raised 45
    degrees from it (the centre height), within `position_tolerance_mm`.

  A model outside one is refused before any move, with what was measured
  ("its model's cutting corner is 0.5000 mm beyond the declared insert's
  toward (X ..., Y ..., Z ...)"): it is misplaced or a different insert,
  and camlib does not align it. The tolerances have no defaults and must
  cover the insert mesh's own error. A model without its insert cannot be
  compared: `without_insert_reason=` (`TurningModelWithoutInsert(reason=)`)
  states where its placement comes from, and the check is then the
  caller's.
  The engine compares the projection of the model's triangles with the
  declared insert pieces in both directions. It checks whole triangles across
  piece boundaries, including the sides of notches and projected openings.
  It refuses a discrepancy outside the allowance or a comparison it cannot
  certify. Relief hidden behind the projected surface still needs the separate
  assembly collision check.
  Its allowance propagates the same
  declared position and edge-angle bounds to the full insert's extent
  (`position_tolerance_mm + 2 R sin(edge_angle_tolerance_deg / 2)`). Nothing
  is fitted. Round inserts need no straight edges; a sharp corner uses the
  whole declared body to locate its cutting-face plane before the same
  corner/radius/position checks.
- **The errors a model adds**, all on the safe side (the checked body
  contains the real one; a tight fit may be refused, never passed):
  - `surface_error_mm`: every point of the real surface lies within it of
    the mesh. The body is grown by a cube of that half-size, so it reaches
    up to that much farther along X, Y and Z (up to √3 times it at a
    corner).
  - `axial_resolution_mm`: the body is checked in slices across Z of this
    width. In a bore each slice is as large across as the body gets
    anywhere in it (its convex section, which loses nothing: only the
    largest radius can meet a bore wall); outside, each slice is the convex
    hull of its projection on XZ. The body is over-estimated along Z by
    less than one slice (inside), or by the hollows of its underside within
    one slice (outside). A neck, a relief behind the head or a block far
    along the bar stay as they are: the model is not replaced by its hull.
  - The mesh must be a closed surface. Faces tessellated separately need
    not share vertices: an edge with no face on its other side within
    twice the mesh's error is refused as open; camlib does not repair it.
    A triangle with zero area before or after placement is refused by its zero-based
    index, for body and insert models alike. Repair or export that facet
    again; it is never silently dropped. No area tolerance is added.
    Seam mating is continuous: each sub-edge's two endpoints must lie in
    one reverse edge's radius-`2 surface_error_mm` capsule, whose convexity
    proves the whole sub-edge covered. Isolated samples never certify a
    seam. Unresolved floating-point or excessively fragmented cases refuse
    and need a watertight re-export.
  - The stated error is the caller's: `export_surface_mesh` bounds it for
    planar, analytic and B-spline faces and refuses surfaces it cannot bound.
  - Optional `max_hull_error_mm` opts into bounded slice hulls. The engine
    retains at most 32 original hull vertices, computes the largest distance
    of the original hull to that inner polygon, and grows it by a square
    that contains that distance's disk. The result contains the exact hull
    and adds at most the declared outward error (independently of the
    existing axial enclosure); its mesh error is grown on top. The final
    section has at most 36 vertices, or 72 per prism. A budget too small
    refuses; omit it to retain exact hulls. Bounds include this additional
    error, operation reports record `max_model_hull_error_mm`, and the
    option/mesh remain in saved runs. All prisms and collision checks stay.

    Measure this tradeoff with the Release driver using
    `python bench/model_bodies.py --output /path/to/result.json --repeat 3`.
    It builds the public-API `model-body-cost` example in Release, uses the
    existing bore with an explicit 0.015 mm pass depth (hundreds of moves), runs
    controls sequentially on the same host and requires identical motions
    and stock. Input decoding is outside the native timer; cold native
    planning includes reduction, while warm complete plans measure the
    per-move work with every check. Short streamed runs mix delivery/startup
    into operation timings and are not a native per-move measurement.
    Results describe those inputs and that host, not a timing guarantee.
- The checks run on the slices, not the triangles. A model is reduced once
  (and kept: a run asks for a tool's body at every operation); consecutive
  slices of one section are one prism, so a straight bar is a single piece
  however many triangles run along it. A move's work then grows with the
  prisms' vertices: the facets round each distinct section. A coarser
  `axial_resolution_mm` or tessellation gives fewer.

Milling holders have the same need. A holder turns with the spindle, so the
body to check is what its model sweeps about the tool axis:
`camlib.tools.holder_sections_from_mesh(mesh, tip_mm=, axis=, stickout_mm=,
gauge_length_mm=, axial_resolution_mm=)` returns the `HolderSection`
cylinders of a `ToolAssembly` (per slice along the axis, the largest radius
the model reaches, the mesh's error added), from a mesh such as
`camlib.cadquery.step_mesh(path, max_error_mm=)` with its declared
placement (the model point of the tool tip and the unit direction of the
axis toward the spindle). A model that starts below the declared stickout,
does not span the range, is open, or contains a zero-area facet is refused.
The resulting sections use the ordinary assembly, stock and scene checks;
a mesh-derived milling holder is checked against fixtures on each move too.

A lathe setup posts (`job.post_nc`, `job.post`) with any `Machine` whose `planes` include `"xz"`: arcs
are written in G18. `GCodeDialect(x_diameter=True)` writes X as a diameter
(arc I stays a radius, as on FANUC and Centroid lathes); for LinuxCNC declare
`lathe_radius_mode="G8"` (radius X) with `with_commands`.
Arc direction follows the coordinates, not the picture: camlib's x is the
radius on the tool's side of the axis, and an arc turning from +Z toward +X
is `G3`, the other way `G2` (counterclockwise and clockwise seen from +Y of
a right-handed X, Y, Z: LinuxCNC G-code reference, G2/G3; FANUC operator's
manual, circular interpolation in the ZpXp plane). A front-turret machine
drawn with X downward shows the same arcs mirrored, with the same words.
Premise: the machine's X+ points from the spindle axis toward the tool; a
machine cutting at negative X is not modelled. Finishing a profile with arcs
therefore needs a machine with `arcs=True` and exactly writable arc words,
or an explicit `lowering=` choice ([Arcs that cannot be written
exactly](posts.md#arcs-that-cannot-be-written-exactly)):
`LoweringOptions(native_arcs=True)` keeps the writable arcs and turns the
rest into checked line segments, `LoweringOptions()` every arc. A chord of
an arc round a convex feature passes inside the arc, toward the part, by up
to `chord_tolerance_mm` (0.0025), and the posted program's replay checks
the insert against the part with the setup's `tolerance_mm`: keep the chord
tolerance below it, or the lowered program is refused as cutting into the
part. The [Centroid CNC12 lathe post](centroid-lathe-post.md)
is a complete controller example (diameter X, T0101, G96/G50, G99, G32), as
is the [FANUC lathe post](fanuc-lathe-post.md) (G-code system A).

From CAD: `camlib.cadquery.turning_section(solid)` returns the `profile` and
`bore` of a solid turned about its Z axis (front face toward +Z), lines and
arcs kept exact. It refuses a solid that is not a solid of revolution (its
volume differs from the half-section revolved: flats, cross holes, keyways),
closed voids, chambers on the axis open to neither end, undercuts and
other curve types. Rectangular grooves in the front face come back as
`s.face_grooves` (`TurningSetup.from_section(s, ...)` takes all three). A
hole in the chuck-side end, which this side cannot turn, comes back as
`s.back_bore` ([second chucking](#second-chucking)).

```python
s = camlib.cadquery.turning_section(part.val())
turning = camlib.TurningSetup.from_section(s, chuck_z_mm=-50, clearance_mm=2, tolerance_mm=1e-3)
```

The turning stock is removed by everything the insert sweeps: its nose
exactly and its straight sides. Material may reach an insert only through
its cutting edges: a move whose back (non-cutting) side leads into stock is
refused, and stock beyond the edges' reach is left for the holder check, so
a depth of cut beyond the cutting edge is refused.

### Second chucking

A turned part is normally made in two chuckings: one end is turned, the part
is taken out, turned end for end and gripped on a diameter the first
chucking finished, and the other end is turned. Each chucking is its own
lathe `Setup` with its own program. Four declarations make the pair:

- **The jaws on the work: `TurningSetup(grip=ChuckGrip(length_mm,
  radius_mm))`.** Without a grip the part must lie wholly in front of the
  chuck face `chuck_z_mm`, and a chuck face along the part is refused. With
  one, the jaws hold the work from `chuck_z_mm - length_mm` to `chuck_z_mm`,
  closed on `radius_mm`, and the chuck face may sit along the part. Before
  anything is planned the grip is checked against the setup's stock: over
  the whole held length the stock must be the cylinder of that radius,
  within the setup's `tolerance_mm` (jaws hold a parallel diameter; the
  stock cell its own end face lies in need only be no larger), it must
  reach that far, the part may not be larger than it there, and some of the
  part must lie in front of the chuck clearance. A chuck face set by mistake
  onto a shoulder, a taper, a fillet or no material is refused, naming the
  stretch of stock that is not the cylinder.
- **The stock the first chucking left: `TurnStockSpec.from_turned(stock,
  reversed=True, z_shift_mm=...)`.** `stock` is the first setup's finished
  stock (`state.stock()`). `reversed=True` turns it end for end (z becomes
  `z_shift_mm - z`), `z_shift_mm` places it in the second setup's
  coordinates; ends with no material left (the faced-off front) are dropped.
  The cells keep their radius bounds, so the second setup's stock is the
  first one's, cell for cell, where the two grids line up, and otherwise
  each bin holds the bounds of the cells it overlaps (the same stock known
  less sharply, never less material). A blank that was not turned by camlib
  is declared the same way: `TurnStockSpec(..., sections=(TurnStockSection(
  z_mm, outer_mm, inner_mm), ...))`, the sections tiling the stock's length.
- **What each chucking turns: `TurnRough(z_from_mm=, z_to_mm=)` and
  `TurnFinish(z_from_mm=, z_to_mm=)`.** The operation's nose centre works
  between the two z (either may be left out); the path is cut exactly there.
  With `z_from_mm` inside the profile, roughing passes start a clearance in
  front of it and finishing feeds in radially at it; the move checks decide
  whether the insert can (a rapid into stock, or an insert's back leading
  into it, is refused). Each roughing pass is reached by a rapid down to its
  level there, as a stock removal cycle reaches its passes from its start
  position in front of the material and returns to its clearance plane at
  rapid (Haas lathe, "G71 O.D./I.D. Stock Removal Cycle", Type I details, in
  Haas Lathe Programming Manual, Haas Factory Outlet, rev. 12/2024, p. 32);
  it has no entry into stock standing ahead of a pass. So where the stock in
  front of `z_from_mm` has not been turned down below a pass, `TurnRough` is
  refused before any move, naming the pass, `z_from_mm`, the stock standing
  in front of it (its z range and radius) and the fix: rough the stretch in
  front first (a `TurnRough` with `z_to_mm` at the bound), or give a
  `z_from_mm` where the stock in front is already down. Where the part
  itself stands in front above the pass (a smaller diameter behind a
  collar), the refusal says so: that stretch is turned from the part's other
  end, or grooved. A `z_to_mm` behind the chuck clearance is refused.
  Each pass runs from where it starts and stops where the nose-centre path
  stands above it, the path between `z_from_mm` and that start included: a
  pass that the profile in front of `z_from_mm` stops before it enters the
  window removes nothing there, unless it goes on over that profile into
  the window along it (type II, see `TurnRough`): a barrel tapered toward
  the chuck is roughed in a window behind its front face that way. Behind a
  front the tool cannot follow down (a collar's far shoulder at the bound),
  the window's profile lying below that front is not turned to its
  allowance; `TurnRough` lists it in `left_for_another_tool_z_mm`, apart
  from the rest of the profile outside the window, which a bounded
  operation (either bound, or a grip) lists in
  `left_for_another_setup_z_mm` (in each, ranges that meet are joined).
  Turn it from the part's other end, or groove it.
  The bar may be well over the largest diameter (45 mm for a 30 mm collar):
  roughing then leaves a wall at `z_to_mm`, each of its passes leaving it
  at 45 degrees as before, and the finishing pass feeds out along X up
  that wall to above the bar before any rapid (see `TurnFinish`).
- **A hole in the chuck-side end: `turning_section(solid).back_bore`.** A
  part bored from one end reads turned around: the hole this side cannot
  reach comes back as `back_bore` (from the chuck-side face to its deepest
  point) instead of a refusal, and is the `bore` of the same solid read from
  its other end.

Nothing behind the chuck face is machined, in any setup. With a grip:

- An operation whose own target is behind the chuck face (a facing depth, a
  groove, a part-off, a thread end, a drilling or boring depth) is refused
  before any move, naming the chuck face and the jaws.
- Roughing and finishing stop at the clearance in front of the chuck face
  (`chuck_z_mm + clearance_mm`), exactly; their reports list the part's z
  ranges they did not turn, `left_for_another_setup_z_mm`, as does a bounded
  operation without a grip. That is a statement, not a failure.
- Every move's insert and holder are checked against the chuck face as
  before, the posted program's moves included; a refusal says the jaws hold
  the work behind that face.
- The material check compares the whole part with the stock, the held end
  included: its `held` entry gives the jaws' z range and how many cells of
  leftover lie behind the chuck face, and each such finding carries
  `behind_chuck_face`. After the first chucking that is the other end's
  material; after the second it is zero where the first chucking finished
  the diameter the jaws are on.

```python
# A shaft 60 mm long: 20 mm and 24 mm diameter ends, a 30 mm collar between.
# First chucking: the sawn bar (32 mm x 64 mm, 2 mm to face off each end) in
# the jaws by 18 mm; the 20 mm end and the collar are turned.
first = camlib.Setup(
    "first", stock=camlib.TurnStockSpec(-62, 2, 16), tools=tools, initial_position_mm=(30, 0, 20),
    operations=(camlib.TurnFace("face", "cnmg", 0, feed_mm_rev=0.15, rpm=1000),
                camlib.TurnRough("rough", "cnmg", z_to_mm=-40, feed_mm_rev=0.25, rpm=1000),
                camlib.TurnFinish("finish", "cnmg", z_to_mm=-40, feed_mm_rev=0.1, rpm=1200)),
    turning=camlib.TurningSetup(
        profile=((0, 0, 0), (10, 0, 0), (10, -20, 0), (15, -20, 0), (15, -40, 0), (12, -40, 0), (12, -60, 0)),
        chuck_z_mm=-44, grip=camlib.ChuckGrip(length_mm=18, radius_mm=16),
        clearance_mm=2, tolerance_mm=1e-3))
with camlib.Job("shaft-1", "1", (first,)).record("first", rapid_mm_min=6000) as run:
    run.wait()
    player = camlib.Player(run)
    player.seek(camlib.Cursor(run.status()["available"]))
    left = player.state.stock()                      # what the first chucking left

# Second chucking: turned around (the old z -60 is the new front face, z 0),
# gripped on the finished 20 mm diameter, 5 mm of it in front of the jaws.
second = camlib.Setup(
    "second", stock=camlib.TurnStockSpec.from_turned(left, reversed=True, z_shift_mm=-60),
    tools=tools, initial_position_mm=(30, 0, 20),
    operations=(camlib.TurnFace("face", "cnmg", 0, feed_mm_rev=0.15, rpm=1000),
                camlib.TurnRough("rough", "cnmg", z_to_mm=-20, feed_mm_rev=0.25, rpm=1000),
                camlib.TurnFinish("finish", "cnmg", z_to_mm=-20, feed_mm_rev=0.1, rpm=1200)),
    turning=camlib.TurningSetup(
        profile=((0, 0, 0), (12, 0, 0), (12, -20, 0), (15, -20, 0), (15, -40, 0), (10, -40, 0), (10, -60, 0)),
        chuck_z_mm=-45, grip=camlib.ChuckGrip(length_mm=15, radius_mm=10),
        clearance_mm=2, tolerance_mm=1e-3))
```

Each setup is posted and released like any lathe setup (`job.post_nc`).
Without `z_to_mm` the first finish could not follow the collar's far
shoulder down (the insert's trailing edge cannot): it would bridge it at
the trailing edge's angle to the chuck clearance and report the profile
under the bridge in `left_for_another_tool_z_mm` (#458). With it, that
shoulder is the second chucking's, which turns it as a shoulder facing the
tool.

Premises and limits, stated rather than assumed:

- The chuck is a half-space: everything behind `chuck_z_mm` is closed to
  every tool part, at every radius. It contains the entry-inhibition area
  a lathe control checks tool tips against (the jaws' outline, set by their
  length and depth and the chuck's position: FANUC Series 0i-TD Operator's
  Manual, lathe system, B-64304EN-1, "Chuck and tail stock barriers")
  whatever the jaws' own dimensions, so `chuck_z_mm` is the face of the
  jaws (their end toward the tool), not of the chuck body. A hole is
  therefore not bored or drilled past the jaw face in the chucking that
  holds that end.
- The grip is on an outside diameter. Holding in a bore, a collet on a
  taper, soft jaws on a contour, a tailstock, a steady rest and a
  sub-spindle transfer are not modelled.
- camlib checks that the grip is geometrically what was declared. It does
  not judge whether it holds the part against the cut: jaw type, pressure
  and the cutting forces are not known to it.
- The carried stock is the first run's stock model, not a measurement of
  the part: where the part is put back (`z_shift_mm`) and how true it runs
  in the jaws are the setup's to state and the operator's to achieve.
  Removed face-groove rings are not carried (they count as possible
  material).
- Each chucking's program holds only the portion of the profile it turns,
  as the contour between the P and Q blocks of a stock removal cycle does
  (the same FANUC manual, "Stock removal in turning (G71)" and "Finishing
  cycle (G70)"). The bounds are of the nose centre; the nose itself reaches
  one nose radius past them, outside the part.

## Probing and tool setting

camlib plans, simulates and posts probing cycles; it never reads their
results back from a machine (it never talks to one). Each operation is one
cycle with a touch probe, `camlib.ProbeTool(id, ball_diameter=,
stem_diameter=, stylus_length=, body_diameter=, body_length=)` (no defaults:
the ball is the calibrated effective diameter; the stem is checked as the
shank and the body as a holder section), or, for tool setting, with the
cutting tool being measured:

| Operation | Measures | Stores |
| --- | --- | --- |
| `ProbeSurface(start_mm, axis, surface_mm)` | One surface square to X, Y or Z, from `start_mm` along that axis and back (Z from above) | That axis of `update_work_offset` |
| `ProbeOutsideCorner(corner_mm, z_mm, material, inset_mm, clearance_mm)` | The Y face, then the X face, each `inset_mm` along it from the corner and from `clearance_mm` away, over the clearance plane | X and Y |
| `ProbeInsideCorner(corner_mm, z_mm, material, clearance_mm)` | The Y wall, then the X wall, from one start `clearance_mm` from both | X and Y |
| `ProbeBore(center_mm, z_mm, diameter_mm)` | +X, -X, +Y, -Y from the centre | X and Y (the centre) |
| `ProbeBoss(center_mm, z_mm, diameter_mm, clearance_mm)` | +X, -X, +Y, -Y from outside, over the clearance plane | X and Y (the centre) |
| `ProbePocket(center_mm, z_mm, axis, width_mm)` | + and - across X or Y from the centre | That axis (the centre) |
| `ProbeWeb(center_mm, z_mm, axis, width_mm, clearance_mm)` | + and - across X or Y from outside | That axis (the centre) |
| `ToolSetLength(contact_mm, clearance_mm)` | The tool's tip down onto a tool setter's contact face | The tool's length register |
| `ToolSetDiameter(setter_center_mm, setter_top_z_mm, setter_diameter_mm, depth_mm, clearance_mm)` | The cutter's side against the setter's round face from +X and from -X | The tool table radius |

`material` gives the side of each face where the material lies (+1 or -1
per axis). `z_mm` is the probe tip: the probe's controlled point is the
bottom of the stylus ball, so an XY touch happens one ball radius above it.
Every operation takes `clearance_z_mm` (rapids reach the cycle over it; a
stylus cycle's protected retract height), `search_mm`, `measure_feed_mm_min`,
`return_feed_mm_min`, `tool_number`, `length_register` and `work_offset`.
Stylus cycles also take `position_feed_mm_min` and `update_work_offset` (the
offset corrected: new offset = active offset + measured error, in the axes
the feature measures; Renishaw Inspection Plus `S`, LinuxCNC `G10 L2`). Tool
setting takes `spindle_rpm` (0: stopped) and `spindle_direction`: camlib
assumes neither.

```python
probe = camlib.ProbeTool("probe", ball_diameter=4, stem_diameter=3, stylus_length=50,
                         body_diameter=40, body_length=60)
corner = camlib.ProbeOutsideCorner(
    "datum", probe, corner_mm=(0, 0), z_mm=5, material=(1, 1), inset_mm=5, clearance_mm=5,
    clearance_z_mm=20, search_mm=2, position_feed_mm_min=1000, measure_feed_mm_min=100,
    return_feed_mm_min=1000, tool_number=20, length_register=20, update_work_offset=1)
```

The moves of a cycle:

- **Protected positioning** (`probe_position`): every stylus move below the
  clearance plane that is not measuring stops the machine if the stylus
  triggers (LinuxCNC `G38.3` and a trip check; Inspection Plus `O9810`).
- **Measuring** (`probe_measure`, then `probe_touch`): the surface is expected
  within `search_mm` of its nominal position. The measuring move is planned up
  to `search_mm` before the expected contact, where nothing may be touched (the
  whole assembly is checked against stock and scene bodies like a rapid), then
  over the last `search_mm` to the expected contact, where only the stylus ball
  (or the measured cutter) may touch: the stem and body stay checked. The
  controller searches `search_mm` beyond the expected contact.
- **Back** (`probe_return`) to where the measuring move started, at
  `return_feed_mm_min`; the ball is not checked (it starts touching).

Probing moves never remove simulated stock, and their whole assembly is
checked for stock contact without the removal certificates a cutting move
earns. Avoid areas are honoured like rapids. A probe never cuts: any other
operation with a probe tool is refused, as is a stylus cycle with a cutting
tool, a running spindle under a probe, a measuring move no longer than its
search, and a probing height at or above the clearance plane.

What a cycle stores (the operation report's `stores`) is a premise for the
rest of the program, recorded in it; camlib cannot check it. Also premises:
the probe's calibration (ball size, the trigger point as the length), the
controller's stopping distance after a trigger within the stylus overtravel,
the features existing within `search_mm` of nominal, and no G5x rotation. The
tool setter is declared in the setup's work coordinates (declare its body as
a scene fixture to check the moves around it), so a program refuses a tool
length set after it probed its own work offset. `ToolSetDiameter` stores the
full radius, not wear: camlib's wear compensation on that tool afterwards is
refused.

Posts write cycles through the dialect's declared probing back end
([Postprocessors](posts.md#probing)): LinuxCNC `G38.x`, or Renishaw Inspection
Plus macros on FANUC. The decoder reads every move back from the written
blocks, and each is compared with the plan.

Layout references: LinuxCNC G-code reference (G38.n, G10 L1/L2/L10,
numbered parameters, `docs/src/gcode` in LinuxCNC 2.9); Renishaw *Inspection
Plus software programming manual* H-2000-6031 and H-2000-6222 (chapters 5 and
7: O9810, O9811, O9812, O9814, O9815; chapter 9 feedrates). Probing on tilted
work planes waits for #2 and #5.

## Tools

`camlib.tools`: `EndMill`, `BallEndMill`, `BullEndMill(corner_radius=...)`,
`Drill(point_angle=118)`, `ChamferMill(angle=90, tip_diameter=0)`,
`ThreadMill(diameter=, tooth_height=, neck_diameter=, neck_length=)`,
`Tap(drill_diameter=, thread_length=, shank_diameter=)`,
`TSlotCutter(diameter=, width=, neck_diameter=, neck_length=)` and
`KeyseatCutter` (a cutting disk on a narrower neck),
`LollipopCutter(diameter=, neck_diameter=, neck_length=, cutting_length=None)`
(a sphere on a neck), `DovetailCutter(diameter=, angle=, cutting_length=)`
(widest at the tip, the flank `angle` degrees from the tip face),
`BoringBar(diameter=, bar_diameter=, reach=, insert_length=1)`,
`Torch(kerf_width=, nozzle_diameter=6, body_diameter=30)` and
`LaserHead(kerf_width=, nozzle_diameter=3, body_diameter=25)` and
`ProbeTool(ball_diameter=, stem_diameter=, stylus_length=, body_diameter=,
body_length=)` (complete assemblies). The cutter helpers take
`diameter`, `flute_length`, `overall_length` and optional `shank_diameter`,
`flutes`, `center_cutting`, `material`, `name`; `neck=Neck(diameter, length)`
models a reduced neck above the flutes. A
`ToolAssembly(id, cutter, stickout_mm, gauge_length_mm, holders)` adds how far
the tool sticks out of the holder, the gauge length (spindle gauge line to tip,
the length offset) and `HolderSection(z_min_mm, z_max_mm, radius_min_mm,
radius_max_mm)` cone sections above the tip, which the collision checks use.

## Speeds and feeds

Every operation requires `spindle_rpm` and `feed_mm_min` (and its other
feeds). To compute them from the tool maker's cutting data:

```python
from camlib.cutting import cutting_data

data = cutting_data(tool, surface_speed_m_min=200, feed_per_tooth_mm=0.05,
                    radial_engagement_mm=1.5, max_rpm=12000)
op = Pocket(..., spindle_rpm=data.spindle_rpm, feed_mm_min=data.feed_mm_min)
```

It applies n = 1000·Vc/(π·D) and vf = n·z·fz, raises fz for radial chip
thinning below 50% engagement (`chip_thinning=False` turns that off), uses the
effective diameter of a ball end mill at a shallow `axial_depth_mm`, and caps the
speed at `max_rpm` (reported as `rpm_limited`). The result (`CuttingData`) also
gives the `effective_diameter_mm` it used. camlib does not pick cutting data.

## Not supported

4/5-axis motion. Supplied toolpaths for turning and for plasma/laser cutting
(`SuppliedToolpath` is three-axis milling). Surface finishing needs surfaces reachable from above (a
part seen as a height map). Undercuts are cut with `Undercut` on tri-dexel
stock only; lollipop finishing along an undercut edge (a surface strategy)
is not supported yet.

For opt-in drilling tool/rate proposals from explicit manufacturer or shop records, see [Declared drilling recommendations](drilling-cutting-data.md). Existing operations retain the ordinary validation and export path.
