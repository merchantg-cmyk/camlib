# Architecture

How camlib fits together, for developers (human or AI) changing it. User
documentation starts at [getting-started.md](getting-started.md); the reasons
behind the design are in [DECISIONS.md](DECISIONS.md).

## Layers

| Layer | Where | Role |
|---|---|---|
| Rust engine | `src/` (crate `camlib`) | Geometry, toolpath planning, stock, verification, posting checks |
| Stream process | `src/bin/sim_stream.rs` (`cam-sim-stream`) | Runs a setup and streams binary frames on stdout |
| Rust post | `src/gcode/`, `src/post_job.rs`, `src/bin/post_job.rs` (`cam-post`) | The default post, its decoder and the export gate without Python (JSON in, JSON out; issue #120) |
| Python extension | `bindings/python/` (`camlib._native`) | Buffer kernels, posting intent and decoding, region engine, native receivers |
| Python API | `python/camlib/` | Jobs and setups, operations, tools, machines and posts, runs, playback, export |

The Python API is the public interface. It declares inputs and consumes results,
while the Rust side does the planning and the checking.

## One run, end to end

1. **Declare.** A `camlib.jobs.Job(id, revision, setups)` holds `Setup`s. A
   setup has stock (`StockSpec` for milling and thermal, a box or a closed mesh
   given with `StockSpec.from_mesh`; `TurnStockSpec` for a lathe), tools, operations in order and a start position. A lathe setup also
   has `turning=TurningSetup(...)` (the part profile, chuck and tolerances).
2. **Compile.** `Job.compile()` validates the job and turns each setup into a
   manifest (JSON). The job revision binds a digest of the whole content, so any
   change to inputs is a new revision.
3. **Run.** `camlib.simulation.Simulation(**setup.simulation_options())` starts
   `cam-sim-stream`, sends the manifest, and reads frames back.
   - Milling and thermal: `regeneration::run` (`src/regeneration.rs`) plans
     each operation with `OperationPlan::prepare_with_stock`, pulls moves with
     `next_motion_with_stock`, sweeps each move through the stock and sends it
     with its stock change. Operations can be served from a regeneration cache.
     A `SuppliedToolpath` (`src/supplied.rs`, #157) is one more
     `OperationPlan`: it hands out the caller's moves unchanged, after the
     standard rapid travel to the first, so nothing downstream tells them
     from planned moves. Such a run must configure the stock contact check.
     The run driver adds the moves a setup states between operations
     (`regeneration::after_operation`): the retract before a tool change in
     place (`ToolChangeInPlace(retract_gauge_z_mm=...)`, #374) and, after
     the last operation, the moves to the stated end position
     (`Setup(end_position=EndPosition(...))`, #378). They are
     ordinary motions of the operation they follow, sent before its end, so
     receivers, checks, playback, posts and decoders handle them as any
     planned move; they are never part of that operation's cache entry, and
     the tool-change pose is still computed by every consumer from the
     position they leave.
   - Lathe: `regeneration::run_turning` plans each operation with
     `turning::ops::TurnSession` when the run reaches it. Every move carries its
     exact `TurnDelta`.
4. **Receive.** `simulation.stock_state()` picks the receiver: `StockState`
   (height field, validated by native buffer kernels),
   `turn_state.TurnStockState` (the native `TurnReceiver`) or
   `dexel_state.DexelStockState` (the native `DexelReceiver`). **Every frame is
   checked against the receiver's own stock before it commits**: cursor,
   attribution, continuity, each changed cell's old value, material only removed.
5. **Consume.** `Simulation.run_operations()` yields:
   - `Update`: one move and its stock change;
   - `OperationUpdate`: an operation's begin, mid-operation events and end,
     with its report;
   - `VerificationUpdate`: per-move check results;
   - `ProgressUpdate`, only when asked (`progress_interval_s`): planning
     progress, see *Planning progress* below.
6. **Keep and replay.** `camlib.playback.RecordedRun` records frames and
   checkpoints to a directory. `Player` seeks by restoring the nearest
   checkpoint and replaying, including partway through a move. A run can be
   saved and reopened without replanning (`persistence.py`).
7. **Post.** See *Posting* below. `Job.post_nc` gives checked NC text, and
   `Job.post` gives a `posted.PostedRun` whose posted program is replayed on the
   stock. Both refuse unaccepted findings at export (`camlib/export.py`).

## Frames

Binary frames: a 20-byte header (`CAMLSTRM` magic, version, kind, length,
CRC-32), then the payload. Kinds (`src/stream.rs`):

| Kind | Name | Holds |
|---|---|---|
| 1 | Chunk | One milling or thermal move and its height-field cell changes |
| 2 | Checkpoint | The full committed stock and cursor, with the tool in the spindle at that position (#168: a tool change in place is measured from exactly it; a checkpoint written before it was recorded still restores, and such a change is then refused); a producer's also ends with its material checks' per-move proof states (`CAMPRF01` section, #108) and the stock's committed cleared columns (`CAMCOL01` section; decoded sweeps are validated, and a section bound to other cells is dropped). A checkpoint without that section (a consumer's, or one written before it existed) still restores, but the resumed stock cannot use the union rule for passes before the checkpoint: those cells keep their looser upper bound until another pass clears them. Lower bounds are unchanged and no cell is ever lower than the uninterrupted run's, so the difference is only on the safe side |
| 3 | Manifest | The canonical manifest (its SHA-256 binds every later frame) |
| 4 | End | The run finished; final cursor and position |
| 5 | Preview | A partial move's stock (not committed) |
| 6 | Restored | A cursor restored from a checkpoint |
| 7 | Operation | An operation's begin, events or end, with its report (JSON) |
| 8 | Verification | A check record for a move or a material stage (JSON) |
| 9 | Control | Typed control events (version 2 runs) |
| 10 | Turn chunk | One lathe move and its turning stock change |
| 11 | Dexel chunk | One milling move on tri-dexel stock and the rays it changed |
| 12 | Progress | Planning progress (JSON); sent only when asked, never stored (#198) |

Every frame carries the run id, revision and manifest digest. A frame from
another run or revision is refused.

## Planning progress

`src/progress.rs` (#198). The `operations` command's `progress_ms` asks
`regeneration::run_with_progress` for kind 12 frames: which operation is being
planned, and a fraction with its basis where the planner can count one
(`OperationPlan::progress`: levels, passes, or the engagement front's
reachable area), else none.

- **Not part of the run.** A progress frame carries no cursor and changes no
  motion id, stock, checkpoint or cache entry. Receivers hand it to the
  application and store nothing: `Frame.parse` (stored frames) refuses kind
  12, so a journal can never hold one. Dropping the progress frames of a run
  leaves exactly the frames of the same run without progress
  (`tests/progress.rs`).
- **A timer thread sends the updates.** The run's `Meter` owns the output.
  With progress at an interval, a scoped thread sends the operation's
  current update at each interval while the planning thread plans, so an
  update is due however long one planner call takes and whether or not it
  polls for cancellation (`python/tests/test_planning_progress.py` measures
  the gaps on slow plans). Both threads write whole frames under one lock,
  and an operation's updates all precede its end control. `cam-sim-stream`
  therefore locks stdout per frame, not for the run.
- **The planners are not involved.** They take no new parameter and keep
  the caller's own cancel signal: the driver reads `OperationPlan::progress`
  after `prepare` and after each move. So a run instantiates the engine for
  exactly the signal types it did before (#194), and a run without progress
  starts no thread and takes no lock.
- **Monotonic in one place.** `Meter::report` keeps the largest fraction seen
  in the operation; `Meter::end` sends 1. The Python reader checks the same
  independently and refuses a stream whose fraction goes backwards.

## Stock models

Stock is **bounds, not samples**. Each cell holds what is *certainly* there and
what *may* be there, and removal moves both conservatively. That is how a check
can say clear, violation or uncertain honestly.

- **Height field** (`src/stock.rs`, `Stock`): an XY grid of `HeightBounds`
  (lower: material certainly up to here; upper: no material above here). Used by
  milling and thermal runs. Moves are swept with the full tool assembly
  (cutter and holder). In a segmented sweep, the distance from each cell
  center to the segment and the cell's half-diagonal determine the radial
  bounds passed to the cutter profile. Both distances use a portable
  Euclidean norm so host math-library rounding does not alter those bounds.
  A flat end mill's constant-height line or XY arc
  lowers a cell's upper bound when the whole cell lies in its swept disk, or
  when the cell, split into sub-squares down to 1/32 of a cell, has every
  sub-square entirely inside this move's disk or inside one committed
  cleared column of the same operation at or below the move's height
  (`Stock::union_covered`). Without this, a cell that two neighbouring
  passes clear between them kept its old top and showed as a thin "needle".
  Sub-squares are tested with their half-diagonal and every path error, so
  material between passes (a hairline wall) keeps its cell up. Only the
  operation's own passes count, so an operation's stock changes depend on
  its starting cells and its own moves (the regeneration cache key); a
  producer checkpoint keeps the columns, so a resumed run lowers the same
  cells. A checkpoint without them (one written by a consumer, such as
  `StockState.write_checkpoint`, or before the section existed, or whose
  columns were kept for other cells) restores the cells alone: the resumed
  stock then lowers only what a single move covers, never less material
  than is there, so its upper bounds can be higher than an uninterrupted
  run's until the operation's own later passes cover those cells. A run
  starts from the whole box, or from a closed mesh
  (`src/stock_mesh.rs`, manifest `stock` with a `mesh`; always build a run's
  starting stock with `RunStockSpec::initial_stock`, since the grid alone is
  the box). The mesh is converted conservatively: a cell's upper bound is the
  highest point of the mesh over the cell's open footprint (facets lying only
  on a cell side belong to the neighbour), and its lower bound is claimed only
  where no other surface lies between the grid's bottom plane and that height
  and facets on that plane close the column from below. Undercuts and voids
  become possible material. `Stock::finished_mesh` returns the closed mesh of
  each cell's upper bound, without T-junctions, which reads back on the same
  grid as the same bounds; it is approximate (`HEIGHT_FIELD_APPROXIMATION`).
  Beside the cells, a natively committed flat cut leaves a record of the
  column it emptied (path, cutter radius, floor). Whole cells cannot show
  that a tool body as wide as the cutter fits where the cutter has been, so
  `Stock::history_clearance` proves it from those records: the body's sweep
  along a move lies inside the union of the emptied columns
  (`src/engagement/cover.rs` states the claim and the proof; exact where the
  move runs on earlier paths, otherwise with the sweeps' own path error and
  no other allowance). The roughing planner's shank check, the sweep's
  cutting-length check and stock contact all use this one proof (#200).
- **Turning** (`src/turning/stock.rs`, `TurnStock`): per z bin, bounds of the
  outer radius and of the bore radius, plus rings certainly removed inside the
  material (face grooves). Lathe moves carry their changes computed by the
  turning planner's move kernel (`Planner::emit` for a line, `emit_arc` for
  an XZ arc), which also checks the insert against the part, bore and chuck,
  and the holder and rapids against the stock. During a cutting move every
  part of the tool but its cutting face is held to the stock as it is at
  each instant: the stock the move found, less what the face has swept by
  then, so a part ahead of or beside the face cannot pass through material
  the same move removes later (`src/turning/rub.rs` states the condition
  and its closed form for a straight move). An arc is checked in pieces
  (each inside the triangle of its ends and their tangents' corner, within a
  quarter of the tolerance), each against the stock the pieces before it
  leave, and committed as one move. The insert that is checked is its body
  off the centre plane (`src/turning/body.rs`) and, where the tool declares
  its insert's size tolerance (ISO 1832 d and m), everything an insert of
  that tolerance can occupy relative to its measured nose
  (`src/turning/size.rs`): the nose and the two cutting edges at it are
  fixed, so the cut and the program do not change with it. A stock that is
  not a bar is declared in its spec as sections along z with a cell's own
  bounds (`TurnStockSpec.sections`); `TurnStock::carried` writes a finished
  stock that way for the next chucking, turned end for end, so the planner,
  receivers, checkpoints and the replay of posted programs start from it
  like from any stock. A setup whose jaws hold the part itself declares the
  grip (`src/turning/chucking.rs`: the grip's checks against the stock, the
  z window roughing and finishing work in, and what is refused behind the
  chuck face).

- **Tri-dexel** (`src/dexel.rs`, `DexelStock`; issue #1): three grids of rays
  along X, Y and Z, each ray a prism (its cell's rectangle times its line)
  holding two sorted interval lists: possible material (outside it the
  cross-section is empty) and certain material (inside it the cross-section
  is full). It holds undercuts. Grids combine only conservatively: a check is
  clear when one grid proves it. The sweep kernel (`src/dexel/sweep.rs`)
  removes the cutting part's sweep conservatively per ray (outer interval
  from certain, inner from possible) and refuses a move whose neck, shank or
  holder may meet possible material unless one grid proves that sweep
  empty. The run keeps a **height view**: per Z ray, the top of the certain
  material from the stock bottom (lower) and of the possible material
  (upper). It is a valid height-field bound, so planners, the retract
  policy, height-field stock contact, the material verifier and the machine
  replay read it unchanged; its native proof records are added only for moves
  that pass under no material. Frames carry ray changes; receivers derive
  the view themselves. Partial moves are swept from the receiver's stock, as
  for turning.

Stock only loses material. A receiver refuses any change that adds material, or
whose old value doesn't match its own stock.

A beam's marking move (`MoveKind::Mark`, after `Event::BeamMark`; #18) is a
fed move that removes nothing (`MoveKind::cuts` is false for it). The height
field does not record the mark; the run carries the move. `Stock::preview_sweep`
refuses a mark over a cell that is or may be cut through, or beyond the
sheet, so a mark after the cut around it fails in the planned run and in the
replay of the decoded program.

A flat cutter's `MoveKind::Air` also removes nothing. It retains its role through
posting and decoding. Before accepting it, native stock replay proves the whole
horizontal cutter sweep inside previously committed clearance, using the decoded
curves for posted output. Touching an already cut flat floor is allowed; XY path
errors remain part of the containment proof. Missing proof or exhausted proof
work refuses the move, independent of optional verification settings.

## Verification

- **Per move** (`src/stream_verification.rs`, records of kind 8): scene bodies
  (fixtures, protected parts as prisms), stock contact (rapids and links must not
  touch stock), machine limits. A prism body is proven by bisecting the move
  with the footprint's 1-Lipschitz clearance at each piece's midpoint, and
  each piece is also bounded by its distance to every boundary segment
  (`src/planar/segment_distance.rs`, #451: end distances, the normal pairs
  and crossings of lines and arcs, rounding only lowering the bound), so a
  move a constant small margin from the boundary (a kerf path beside its
  part) is decided at once instead of in pieces of twice that margin. On
  tri-dexel stock, contact the height view
  leaves uncertain is clear when one ray grid proves the swept assembly misses
  possible material (`DexelStock::proves_clear`); violations come from the
  height view's certain material.
- **Tri-dexel material** (`src/dexel/material.rs`,
  `DexelStock::compare_solid`, Python `DexelStockState.compare_solid`):
  dexel stock against a closed triangle mesh of the part with a stated
  error, undercuts included. Per ray, the part's certain and possible
  intervals come from the centre line's crossings (exact orientations) and
  the band where the ray's prism, grown by the error, meets a facet. A point's
  3D distance never exceeds its distance along a ray, so excess within
  tolerance along the rays proves the check; a cell counts as possible
  excess only when all three grids allow it there. A definite finding needs a
  witness whose exact distance to the mesh, less its error, exceeds the
  tolerance. In runs, the stream's material stages still compare the height
  view with `Target`/`SurfaceTarget`. Where two cut faces meet at an edge,
  every grid's bound spans a whole cell, so the tolerance the rays can
  prove there is about a cell's diagonal; choose `cell_size_mm` against the
  comparison tolerance.
- **Material** (`src/material.rs`, `camlib.material.Verifier`): stock against a
  target (`Target`: planar region and floor; `SurfaceTarget`: mesh). It reports
  leftover material (residual) and over-cut (gouge) as certain and possible
  volumes with per-cell findings. A `SurfaceTarget`'s upper bound over a
  cell takes only facets whose XY projection meets the cell (exact test), so
  a cell inside a through hole is bounded by the target's base. A cell that
  straddles a vertical wall is `possible` in the cell comparison: its
  whole-cell stock bounds hold both the wall and the cut-away side, and cannot
  tell a cut tangent to the wall from one into it. In a run, a material check
  also proves every motion against the target (`src/material/sweep_proof.rs`,
  issues #72 and #106). The tool is eroded by the comparison tolerance less the
  target's declared error. Against a `SurfaceTarget` mesh, the exact section
  contact of `flat::Index::sections_chord_clear` proves it clear. A ball or
  bull-nose end is proven with its real shape (#107): eroded, it is a smaller
  bull lifted by the erosion, and `flat::Index::bull_chord_bound_clear` bounds
  its contact (concave along each edge and chord, so no Lipschitz bound is
  needed at the corner's vertical rim); a corner smaller than the erosion
  falls back to the enclosing flat end, which is sound but conservative. For a
  pointed section, the radius shrinks by `a`, the slope stays fixed, and the
  apex rises by `h = min(B, (1 + slope) * a)`, with `sqrt(2) * a <= B`, where
  `B` is the same tolerance minus source error and numerical guard (#324).
  Every real point maps within `B` of this inner profile: for radius `r >= a`,
  move inward by `a` and upward by at most `a`; for `r < a`, map to the axis.
  The latter squared distance `r² + max(h - slope*r, 0)²` is convex, with
  both endpoint bounds at most `B²`. This retains useful radial clearance at
  nominal faceted hole walls without granting extra allowance to an acute tip.
  Source enclosure, whole-assembly footprints, proof history and export's
  refusal of unaccepted uncertainty remain unchanged. Against a
  prismatic `Target`, the floor is checked exactly and the walls by the region's
  1-Lipschitz signed clearance on bisected chords; the boundary error and floor
  error are the declared error. A possible
  gouge cell that no unproven motion touches is then within tolerance. At such
  cells "within tolerance" is a depth into the part (distance), not a vertical
  height. The report itself stays the cell comparison, reproducible from the
  stock alone; the record's `sweep_proof`, beside it, gives the proven and
  unproven motions and the decided cells. `export.material_status(report,
  sweep_proof)` is clear when the proof decides every possible-only gouge cell.
  A cell is decided only when every motion since the raw stock was proven:
  a producer's checkpoint keeps each proof's state (history flag, proven and
  unproven counts, and the touched cells, one bit per cell, run-length coded
  when smaller), under the frame's run identity and checksum, so a stream
  resumed from it (`StreamProducer::from_checkpoint`, `--resume`, or
  `restore_checkpoint`) decides the same cells as one that never stopped. A
  checkpoint without it (a consumer's) resumes with `history_complete: false`,
  and decides nothing. Work budgets: `max_tile_nodes` and `max_boundary_tests`
  left unset grow with the grid to an upper bound on the work the check can
  need (the full tile tree; per cell, the target's hierarchy nodes, facets
  and edge tests, or per tile the region's segments), capped at the allowed
  maximums. An incomplete report's `stats.stopped_by` names the budget that
  stopped it and, when that bound is within the maximum, the value that
  completes it.
  Lathe runs report
  `turning::ops::material_report` after every operation; there, gouges are
  excluded per move by the planner's exact checks.
- **Export gate** (`camlib/export.py`): a program with unaccepted `violation`
  or `uncertain` results is refused (`ExportRefused`), and nothing is written.
  Callers accept a kind explicitly (`accept={"uncertain"}`). Exports also list
  the checks that were not configured. The refusal names the first result (a
  violation when there is one): a contact's kind and object, or a material
  result's target with its gouge assessment (and residual, when material is
  left); its `findings` hold the motion findings or the material report. A
  refusal with a violation offers no acceptance: a violation is a definite
  fault, changed in the job (#495). A definite gouge names its deepest cell
  (the report's `deepest_gouge`: position and how far below the part, examined
  over every cell whatever `max_findings` keeps) and the moves not proven within
  the tolerance whose assembly reached that cell low enough to leave the stock
  there (a part of the assembly out to radius r, h above the tip, with the tip
  at or below the stock height less h): the only moves that can have cut it
  that deep, as a proven move cuts no deeper than the tolerance (the proof's
  `gouge_moves`; known only for a proof that saw every move since the raw
  stock). An uncertain
  gouge the proof leaves undecided names the gouge tolerance a tangent flat-end
  pass needs (below). A move beyond the
  machine's travel is named with its axis, position and limit, and that
  refusal says to move the parts, the work offset or the start inside the
  travel (#489).

## Posting

1. A `camlib.motion.Program` (typed events: motions, tool changes, spindle,
   coolant, cycles, compensation) and a declared `camlib.post.Machine` (dialect,
   units, decimals, limits, tools, capabilities) go to
   `postprocessor.PostEngine`.
2. A native intent session (`src/post_intent.rs`, `IntentSession` in the
   bindings) tracks modal state and batches source moves.
3. A post class (`GCodePost` and subclasses; the controller posts in
   `examples/*_post.py`) writes words.
4. An **independent decoder** (`GCodeDecoder`, `NativeGCodeDecoder`, or a
   controller decoder) reads the written blocks back into motion, which is
   compared with the source move within the machine's tolerance. A mismatch
   fails the post. The decoder never trusts the post that produced the output.
5. Without Python, `src/gcode/` holds a port of the default post and decoder
   (`GCodePost`, `NativeGCodeDecoder`) driven by the same intent checker, and
   `src/post_job.rs` the whole `Job.post_nc` run (stock replay, machine model,
   export gate). Their output must stay byte-identical to the Python default
   post's (`python/tests/test_rust_post.py`); change both together.
6. Arcs that can't be written exactly at the machine's precision are refused,
   or become checked segments with `LoweringOptions(native_arcs=True)`.
   `camlib.dynamics.schedule` gives acceleration-aware timing and optional feed
   scheduling.

## Identity and determinism

- The manifest's canonical bytes and their SHA-256 bind each run, and a job
  revision binds a digest of its content.
- The same inputs give the same toolpaths. The benchmark (`bench/`) runs from
  frozen geometry, and CI fails when a run's toolpath data differs from the
  per-workload expectations (`bench/expectations/`), on any machine.
- The shared guide graph orders bridge distances with separately rounded
  products, sum and square root; its lazy search uses the same calculation
  for box bounds. This avoids platform-dependent `hypot` results deciding
  which passes are linked. It is an ordering convention, not an accuracy
  improvement.
- For cutter positions and stock bounds, a last-bit difference can change
  which side of a tolerance a point falls on. Milling uses the pinned
  `metallic` routines for distances and angles in these calculations,
  including when the planar offset library trims an arc. Keep the same
  precision from planning through stock replay. Rounding the output can
  conceal a different cut or a different stock bound.
- When investigating a platform difference, compare the input geometry first,
  then the individual motions, stock changes and posted blocks. Aggregate
  lengths and material volumes can agree even when those records differ.

## What is proven and what is not

- **Proven by camlib:** planned moves against stock, fixtures and machine
  limits (where configured); stock against the target, and in a run every
  motion against a surface target (no cut deeper than the comparison
  tolerance into the part); posted output against
  the plan (decoded); finishing chords between samples (certified, not just
  sampled endpoints).
- **Not proven:** posts have not been run on real machines (issue #20); camlib
  cannot know the real work offsets, tool lengths or clamps. A probing cycle
  (`src/probe.rs`) records what it stores on the controller (a work offset, a
  tool length or radius) as a premise; the program after it is checked with
  the declared values, not the measured ones. Display data (stock
  meshes, previews) is approximate. "Possible" material bounds include the stock
  grid's and the target mesh's resolution.

## Traps

- A clear straight rapid does not prove a controller's dogleg rapid clear.
  `tests/verification.rs` and `python/tests/test_machine_clearance_regressions.py`
  include a clamp missed by the diagonal but hit by an axis-first route, and
  a tall fixture hit by a short assembly's holder while its tip stays clear.
  The CNC12 mill decoder rejects G0, and its post uses declared feed traverses
  instead (see [the controller notes](centroid-post.md)). The generic motion
  checker still checks the supplied curve; it does not infer a controller's
  rapid route. A long tool clearing these fixtures proves only the declared
  assembly clear, not the spindle nose or head. The declared machine checker
  (#116, `src/machine`) checks those bodies, independent-axis rapid envelopes,
  machine coordinates and complete caller-supplied tool-change/index sweeps
  against actual decoded output and native stock replay. Export requires it,
  or explicit `unchecked_machine` acceptance. See [machine coverage](machine.md)
  for the exact physical-input contract and unsupported paths.

- Some arcs cannot be written with equal start and end radii at 3 decimals; see
  `docs/posts.md` and issue #58.
- Coarse stock cells inflate "possible" bounds. Compare certain values, or use a
  finer `cell_size_mm`. A finer grid does not decide cells along vertical walls
  cut by the side of a cutter; the per-move proof does, but only when the
  gouge tolerance t exceeds e + k (e + d): the proof shrinks the tool by
  a = (t - e) / k (k = sqrt(2) for a flat end) and grows it by the target
  mesh's `surface_error_mm` e, so a pass that touches a wall or floor d into
  it is proven only while e + d < a. At 3 decimals a tangent pass can sit up
  to d = 0.0007 mm into the wall, and a default CadQuery mesh carries about
  e = 0.0009 mm, which needs t above 0.0031 mm: the default 0.001 mm cannot
  prove tangent walls; 0.005 mm can. A finer target does not remove the
  need: on the adversarial plate (#495) a target meshed at 0.0004 mm
  (e 0.00007 mm) still left 20 of 291 moves unproven at 0.001 mm, as
  rounding alone needs t above sqrt(2) d = 0.001 mm. The refusal names the
  value for the target at hand; set `Options(gouge_tolerance_mm=...)` at or
  above it and no deeper than the part may be cut. Stock and
  target approximations also add up: the stock sweep's
  `SweepOptions.chord_error_mm` (0.002 mm by default) and the target's
  `surface_error_mm` both widen "possible" bounds against the comparison
  tolerance.
- Different CadQuery/OCP versions tessellate the same solid differently. That
  is why the benchmark freezes its geometry (`bench/fixtures/`).
- Mesh seams. A mesh whose neighbouring facets do not share their edge
  vertices (faces tessellated separately, or refined facet by facet) has
  hairline seams; projected, they are slivers and near-touching boundaries
  the planar kernel refuses as ambiguous. Two things keep them out (#241).
  The CadQuery adapter (`python/camlib/_cad_surface.py`) meshes a solid
  watertight: one point per mesh node of the solid (edge-curve points on CAD
  edges, for all faces of the edge), every edge bisected in all its facets
  at once, and the result checked edge by edge before it is returned. Where
  OpenCascade's trim chords cross in UV (such as a zero-angle tangent cusp,
  #360), camlib detects the self-intersection with exact 2D predicates,
  bisects the offending chord at its mid parameter on the real CAD edge in
  every incident face, and lets OpenCascade's mesher triangulate with those
  extra shared nodes before running the same trim and watertight checks. And
  every part shadow (`PreparedRoughingTarget::shadow_simplified`: roughing,
  rest roughing, waterline flat and bull-nose levels, `silhouette_region`)
  is closed by the mesh's declared `surface_error_mm`
  (`planar::close_protectively`: square-join dilation, round-join erosion,
  so it contains the exact shadow), which bridges seams narrower than twice
  that error for meshes from anywhere. A mesh declaring an error of 0 is
  taken as exact and its seams are refused.
- Loose derivative bounds are a cost, not a safety margin. The CadQuery
  adapter proves each facet of a curved face from a bound on the surface's
  second derivatives; a bound three times the real derivative gives three
  times the facets, which every later operation pays for, and around a pole
  (where the real derivative vanishes) it asks for facets down to the
  numeric resolution. So spline faces are bounded in the engine
  (`surface::spline_bounds`, #240): per piece of each Bezier patch, halved
  only as far as the facet in question needs; a rational patch from the
  exact numerators of its derivatives (the quotient rule term by term loses
  what the terms cancel); trims from the control polygon of each chord's own
  span. The kernel's triangulation is only a seed, coarser inside faces than
  on edges for a solid with spline faces. `test_cad_splines` holds the facet
  count against the kernel's own triangulation.
- The Python extension targets CPython 3.12+ (abi3); the Rust MSRV is 1.88.
- Some tests exercise large inputs on purpose: run suites with memory and time
  limits.
- `main` requires CI checks by name. CI skips build jobs for Markdown-only
  changes, and skipped required jobs count as passing.

## Glossary

| Term | Meaning |
|---|---|
| Tip / controlled point | The point a program moves: the tool tip for milling; for turning, each tool's imaginary tip (or nose centre) |
| Nose centre | The centre of a turning insert's nose radius |
| Certain / possible | Lower and upper bounds of stock or of a check result |
| Certified chord | A straight move between two samples proven within tolerance of the surface along its whole length |
| Air cut | A feed move that removes no stock |
| Protected move | A probe move that stops the machine if the stylus triggers (LinuxCNC G38.3 with a trip check, Renishaw O9810) |
| Touch zone | The last `search_mm` of a probing measuring move, where the stylus is expected to touch; only there is the ball exempt from contact checks |
| Rest machining | Cutting only material left by earlier operations, read from the stock |
| R plane | The retract height of a drilling cycle |
| Lowering | Rewriting moves a controller can't take exactly (for example arcs) as checked segments |
| Intent session | The native posting state machine that tracks modal state and source moves |
| Wear compensation | Controller cutter compensation (G41/G42) carrying only the wear; camlib still plans the exact tool-centre path |
| Turret pose | A lathe's start position; the first tool's controlled point starts there, and with the tip kept (the default lathe tool change) every tool's |
| Feed out (lathe finishing) | How `TurnFinish` leaves the work: a feed along X from the end of its path, one clearance, or, where stock still stands beside the nose there (the wall roughing leaves at `z_to_mm` or the chuck clearance under a bar well over the finished diameter), on to the safe radius above the whole stock; the rapid comes after. `Planner::beside_stock` decides it by asking the move kernel's own rapid test of that pose, so the exit changes exactly where a rapid would have been refused |
| Lathe tool change | Where a lathe's tool change leaves the new tool's controlled point (`turning::ops::TurnToolChange`, `Setup(tool_change=TurnToolChange...)`): the tip kept at the start position, the carriage kept (the point moves by the difference of the two tools' declared `carriage_to_tip_mm`), the carriage kept within a stated bound (`CarriageKeptWithin`: no offsets; the new tool is checked over the whole box `old point ± bound` and its rapid to the start position, `regroup_region`, by the planner and again by the replay of the posted program, whose decoder requires that rapid after the `T` word), or the carriage at a stated machine position (that position plus the tool's offset). `TurnToolChange::tip_after` is the one expression the planner, the stream receiver and the replay use; the posted program's decoder places it from the machine's own declaration (`tool_change_position_mode`) |
| Tool change in place | A mill's tool change that moves no axis (`tool_change_position_mode="preserve_spindle"`, `ToolChangeInPlace`): the spindle gauge line stays, so the tip moves along Z by the old gauge length minus the new one. A stated `retract_gauge_z_mm` is a planned rapid of the old tool before the change, not part of the change |
| End position | Where a milling setup states its program ends (`EndPosition`): a Z rapid to a spindle gauge height, then an XY rapid, planned after the last operation. A lathe run ends at its turret pose |
| Export gate | Refusing to write a program while unaccepted check results remain |
