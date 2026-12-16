# Accuracy of the Rust port against OrcaSlicer 2.3.2

Measured, not tuned.  Every table below, and every number the findings quote about the whole set, is produced by `python tests/acceptance/run_accuracy.py` from one run's JSON, so the prose cannot disagree with the tables.  The handful of numbers the findings quote about individual G-code files — loop closure counts, the per-bucket filament accounting, `G2`/`G3` and `G1 Z` counts — were measured by hand from the files that run left under `tests/acceptance/output/`, and each says how.  Nothing in the engine was changed to move a number.

## How to regenerate

```
python tests/acceptance/run_accuracy.py
```

That builds `slic3d --release`, re-extracts the oracle baselines from the 56 ground-truth G-code files, slices all 56 cases, keeps each generated G-code under `tests/acceptance/output/`, and rewrites this file.  Add `--no-build` to reuse an existing binary.

## Oracle and what "match" means

The oracle is 56 G-code files sliced by OrcaSlicer 2.3.2 by hand (`tests/fixtures/accuracy_validation/orca-ground-truth/`).  Three grades are distinguished throughout:

* **(a) exact** — the two values are identical.
* **(b) within the oracle's printed precision** — the oracle prints filament to 2 decimals (`; filament used [mm] = 1221.05`) and time to whole seconds, so anything closer than 0.005 mm / 0.5 s is indistinguishable from exact.
* **(c) a real divergence** — everything else.

Byte-identical G-code is *not* expected: this port is deliberately deterministic where upstream's parallel line collection is not (`triangle_mesh_slicer`, ledger row *"Line collection is deterministic, unlike upstream"*).  Path **lengths** and **counts** are the meaningful comparisons, and that is what the per-feature tables below measure.

## Headline

| Metric | Result |
|---|---|
| Cases in the manifest | 56 |
| Cases that sliced without error | 56 |
| Cases that failed to slice | 0 |
| Layer count exact | **56 / 56** (100%) |
| Filament within the oracle's printed precision (±0.005 mm) | **0 / 56** |
| Filament within ±1% | 56 / 56 |
| Filament within ±2% | 56 / 56 |
| Filament within ±5% | 56 / 56 |
| Filament within ±10% | 56 / 56 |
| Print time within ±1% | 55 / 56 |
| Print time within ±2% | 55 / 56 |
| Print time within ±5% | 56 / 56 |
| Print time within ±10% | 56 / 56 |
| Print time within ±20% | 56 / 56 |

Filament delta distribution: median +0.0%, range -0.1% … +0.0% — **30 of 56 cases run long**, 26 short.
Print time delta distribution: median +0.0%, range -0.6% … +2.3% — **46 of 56 cases run long**, 10 short.  The five Creality `*-P4` cases compare whole-file time, the BBL cases model time (see *Time* below).

Numbers come from `tests/acceptance/output/acceptance-rust.json`, which the slicing run wrote at **2026-10-12 23:54**.  Rendered at `4e459d2 Merge wave 13: re-pin to OrcaSlicer v2.3.2, and close the fidelity gaps it exposed`.  A full run writes and renders together, so those two agree; after a `--report-only` render the rendered-at commit is the *later* of the two and the numbers are still the older run's — compare the timestamp against `git log`.


## What does not match, and why

Ordered by size, worst first.  Each is a gap in a module *outside* this
harness; none was patched here.

### 1. Closed: print time, once the estimator stopped planning an arc as one block

46 of 56 cases run long, 56 are within ±10% and
55 within ±1%, median
+0.04% over the range -0.59% … +2.28%.
Restricted to the 51 BBL cases, where the oracle number really is
comparable, 44 of 51 run long and the median is +0.04%.

Four measurement points:

| Measurement | Median Δ time | Within ±10% | Within ±1% |
|---|---:|---:|---:|
| before wave 6 (report committed at `e86d738`) | −16.4% | 7 / 56 | — |
| immediately after the wave-6 merge | +56.5% | 0 / 56 | — |
| after wave 6's time fixes, before the arc port | −1.51% | 56 / 56 | 10 / 56 |
| this run | +0.04% | 56 / 56 | 55 / 56 |

The −1.51% residual of the third row was localised with
`tests/acceptance/time_split.py` (see *Time* below) to the **estimator** rather
than the exporter or the toolpath, and from there to one piece of pin drift:
v2.3.2 splits every `G2`/`G3` into `G1` segments before timing it, where the
originally pinned `process_G2_G3` planned the whole arc as a single block whose
cruise feedrate was capped by the centripetal acceleration.  Each layer-change
lift — a full-circle `G3 … P1` — lost about 0.08 s that way, which is why the
error scaled with the layer count rather than with the part.  Porting the
discretisation moved the BBL estimator median from −1.411% to +0.037%.

What the earlier measurements did and did not say:

* It was never a path-length problem.  `extrusion_path_mm` is a median
  +0.0% off, and the per-feature path table
  below agrees with the oracle to a fraction of a percent on every extrusion
  class.  The same toolpath was being timed differently.
* The error scaled **inversely with print duration** — over the BBL cases the
  correlation between log(oracle time) and the delta was −0.91 — because it was
  a cost per *layer*.  Shortest in the set: `M10-P15` (306 s, -0.01%), `M10-P1` (322 s, +0.17%), `M10-P14` (322 s, +0.20%).  Longest: `M5-P2` (2250 s, +0.03%), `M2-P2` (2261 s, +0.04%), `M5-P3` (2319 s, +0.03%).
* The mean feedrate per feature bucket (`tier2b_feedrate`, computed by the
  harness but not tabulated below) is within about 1% of the oracle's on
  perimeters, solid surface and sparse infill, so the *commanded* speeds were
  never the difference.

### 2. A brim OrcaSlicer does not lay (0 of 56 cases)

The fixture process profile sets `brim_type = auto_brim`, `brim_width = 5`.
Orca's auto-brim estimator decides these parts need no brim; we treat
`auto_brim` as "always brim" and lay one.  On 0 cases the oracle
has no brim bucket at all and we have one.  On the 11 cases where
both slicers do lay a brim, ours is a median +0.0% on path length.

This is the whole of the filament story.  Summing extruding `E` per `;TYPE:` /
`; FEATURE:` bucket over all 56 pairs of files (XY-moving extrusions only, so
retract/unretract cancels) and subtracting the brim and support buckets, the
residual filament difference has a **median of 1.70 mm and a maximum of
13.51 mm per case**, against parts that use 600–6500 mm.  Per bucket, summed
over all 56 files, the absolute residual is `Internal Bridge` 89.0 mm, `Skirt`
41.1 mm, `Sparse infill` 34.2 mm, and **every other class under 1.3 mm in
total**.  Perimeters, solid infill and the top and bottom surfaces agree to
five significant figures in both length and flow.

Ledger row: *Brim.{hpp,cpp} | brim.rs | partial | … auto-brim estimator and
painted ears not ported*.

### 3. Closed: support extrusion, and the connector that was never drawn (2 cases)

`M2-P5` and `M3-P5` are the only support-enabled cases and were the corpus's
last two real failures, at -6.8% and -8.1% filament.  Both pass now; what is
left is support path a median +0.0% against the oracle and support
interface +0.0%.

The cause was `Fill::connect_base_support` (libslic3r/Fill/FillBase.cpp:2239-2700
plus `mark_boundary_segments_overlapping_infill` (1350),
`base_support_extend_infill_lines` (1826), `emit_loops_in_band` (1947) and
`evaluate_support_arches` (2195)), which `fill_base.rs` carried as a documented
stub falling back to plain `chain_polylines`.  It is reached only from
`ipSupportBase`, and `SupportParameters` selects `ipSupportBase` for *both* the
base and the interface pattern on these fixtures (`support_density` 0.131 and
`interface_density` 0.430, both under the 0.95 threshold), so it owned every
support layer above the first.  `FillSupportBase` produced the right rungs and
nothing joined them: the port was green and unreachable, the same failure mode
as finding 5.

What the shortfall was, and what closing it bought.  Measured by hand from the
files this run left under `tests/acceptance/output/`, summing extruding XY moves
in the `Support` and `Support interface` buckets and matching every oracle
segment against ours.  These `M2`/`M3` files were compared after shifting the
oracle's Y by +2.0 mm: at the time the exporter dropped the P1S
`extruder_offset = 0x2` from `point_to_gcode` (fixed since), so both slicers
had centred the part at Y = 128 but only OrcaSlicer wrote it at Y = 126.  That
is not the only placement difference in the corpus: the `M4` files were also
sliced with the part rotated by OrcaSlicer's arrange (see finding 4), and the
harness now reproduces that rotation from `orca_manifest.json`.

| | `M2-P5` before | after | `M3-P5` before | after |
|---|---:|---:|---:|---:|
| support + interface path, ours | 23 013.53 mm | 29 863.59 mm | 12 502.56 mm | 17 374.25 mm |
| the oracle's | 29 406.63 mm | 29 406.63 mm | 16 793.16 mm | 16 793.16 mm |
| delta | -6 393.10 mm | **+456.96 mm** | -4 290.60 mm | **+581.09 mm** |
| missing: connector jogs | 3 153.37 mm | **105.07 mm** | 1 147.39 mm | **63.32 mm** |
| missing: one line per island per layer at the island edge | 3 344.80 mm | **0.00 mm** | 3 146.00 mm | **0.00 mm** |
| case filament | -6.8% | **+0.3%** | -8.1% | **+1.1%** |

The two structures the finding named are drawn.  Support **interface** is now
exact on both cases (2 392.35 mm against the oracle's 2 392.35, and 1 340.72
against 1 340.70).

Nothing else in the corpus moved.  Comparing the per-case table against the
previous run's, `M2-P5` and `M3-P5` are the only two rows that changed at all.
That is a bound on two changes, not one: `needs_retraction`'s support-island
skips landed in the same window and are what took the retraction overshoot on
these two cases from +53.8% to +22.4% and from +38.3% to +23.7% — retraction is
`E`-neutral over a closed travel, so it moves neither the filament totals nor
the per-feature path lengths this finding is measured in.  For this change the
caller set is also static: `ipSupportBase` is selected in four places, all of
them in `support/support_parameters.rs` and `support/support_common.rs`, so
nothing outside the support wave can reach `connect_base_support` at all.

**The residual, and what it was.**  After that change base support ran *long*
by +1.7% (`M2-P5`, +456.96 mm) and +3.8% (`M3-P5`, +581.08 mm): on every base
layer each island closed its ladder with a self-loop cap around the island
corner, 2.688 mm (`line_spacing - line_half_width`) longer than the oracle's
path, which drew one more rung on the island edge instead.  Nothing in
`connect_base_support` was wrong.  The island polygon was: the port's
`SupportGridPattern` used the `EdgeGrid` backend, the `#else` branch of
`SUPPORT_USE_AGG_RASTERIZER`, which libslic3r/Support/SupportMaterial.cpp:21
`#define`s.  Upstream rasterizes the support polygons with AGG onto a pixel
lattice of `max(extrusion_width + 21, grid_resolution / oversampling)` and traces
the outline on that lattice; the `EdgeGrid` outline sat 16 nm inside it on one
side, which left the last rung 11 nm outside the island and dropped it.  With
`rasterize_polygons`, `contours_simplified`, `dilate_trimming_region`,
`seed_fill_block` and the AGG scanline rasterizer ported, support base and
support interface match the oracle to 0.01 mm on both cases (27 014.28 /
2 392.35 mm and 15 452.45 / 1 340.71 mm), and every support segment of both
oracle files is matched to three decimals except a 1 um rounding on three
interface layers of each.  Pinned by
`support::tests::support_base_and_interface_match_the_oracle_to_the_hundredth`
(the `EdgeGrid` backend misses it by the 456.96 mm above; disabling
`seed_fill_block` misses it by 989 mm).  Two smaller perturbations of the pixel
lattice (dropping the `+ 21`, forcing `oversampling = 1`) do not move these two
cases, so the test does not pin those constants.

Ledger rows: *Fill/`*`* and *Support/SupportLayer, SupportParameters, SupportCommon,
SupportMaterial | support/ | ported* and *Support/TreeSupport, TreeSupport3D*.

### 4. Closed: arc fitting now runs where upstream runs it

Counts here are extruding `G2`/`G3` lines, counted by hand in
`tests/acceptance/output/our-gcode-*.gcode` and the oracle files.  Across the
56 cases we emit 101 819 against the oracle's 101 333 (+0.5%).  An earlier
revision of this finding said 415 against 9300 on `M4-P1`; that predated the
arc fitter's port.  Both `M4-P1` files also carry 207 non-extruding `G2`/`G3`,
the P1S start template and one spiral lift per layer change, which are not arc
fitting.

The volume was right before; the *placement* was not.  Upstream fits in
`PrintObject::simplify_extrusion_path` (PrintObject.cpp:821, through
`LayerRegion::simplify_*` and `Layer::simplify_support_*`) and stores the result
on `Polyline::fitting_result`; `GCode::extrude_loop` then rotates each loop to
its seam and clips the seam gap, and both carry the arcs through and cut the one
at the seam.  This port had no `fitting_result`, so it fitted at emission, after
the rotation, and an arc could run straight through the seam: `M7-P1`'s outer
wall was 447 arcs against the oracle's 741.  Wave 13 ported the table, its
bookkeeping and the simplify passes.  Measured on two full runs of the same base
(`51775a1`, `M4` in the oracle's orientation), before and after that one change:
extruding-move count, median of the absolute delta 0.51% → 0.40%, range
−4.6% … +10.4% → −3.0% … +10.4%, 14 cases better by more than half a point and
none worse; `M7-P1` −4.6% → −0.5% with 741 outer-wall arcs, `M8-P1` −2.7% →
−0.1%, `M10-P15` −3.5% → +0.1%, `M11`/`M12` about −2.5% → +0.3%.  Pass count,
layer counts and the filament median did not move; only `M7-P1`'s filament
did (+0.021% → +0.010%).  With arc fitting off the same step is plain
`simplify(resolution)`, which previously never ran.

Two things that looked like arc-fitting misses were not.  Skirt and brim were
being fitted, which upstream never does (they are not in the collections the
simplify step visits): 618 brim arcs, closed.  And the "1 nm off the chord"
points on `M4` walls are the slice plane crossing each side quad's diagonal;
the slice simplify keeps a Z-dependent handful, upstream too (the oracle's
layer-10 contour wall carries four), pinned by
`fixture_m4_diagonal_crossings_survive_the_slice_simplify`.  Which survive
depends on the part's orientation, which is why `M4` could only be judged once
the harness sliced it the way OrcaSlicer's arrange had turned it
(`orca_placement` in `orca_manifest.json`).

Extruding move count is a median +0.0%
across the set, 0.01% in absolute value, and reaches
+1% on `M4-P2`; the direction-change count is a median
-0.0%.  Ledger: *ArcFitter*, *Polyline*,
*Layer*, *LayerRegion*.

### 5. Closed: the spiral vase filter, and the layer-count miss it caused

Kept as a row because it is the worked example of this report's own failure mode.
`crates/slic3r-core/src/gcode/spiral_vase.rs` was a complete port, including the
`transition_out` pass, and `GCodeGenerator::post_process_layer` carried a
`TODO(spiral-vase)` where upstream's filter goes: the per-layer
`spiral_vase_enable` flag was never computed, so the filter never ran. The port
was green and unreachable. `export.rs` computes the flag and drives the filter
now, `M8-P10` passes, and the layer-count line below reads what it reads.

Its one measurable consequence had been the last layer-count miss.  On
`M8-P10` (`spiral_mode = 1`) upstream's `SpiralVase::process_layer` returns
`new_gcode + transition_gcode` for the final layer, and `transition_gcode`
accumulates every non-extruding line as well — including that layer's own
`; CHANGE_LAYER` header — so Orca emits its last layer twice: once ramping Z,
once flat with tapering `E`.  Orca's own `total_layer_count` is 200 and its
`M73 L200` agrees; its `; total layer number:` header, which is what this
harness reads, counts layer-change tags and so reports 201.  Our Z ladder for
that case is 0.2 … 40.0 in 200 steps and matches the oracle's level for level,
and the duplicated closing pass is emitted with the filter wired.

Layer counts still not matching: none.

### Secondary effects, measured but smaller

* **Travel and retraction.**  Our travel move count is a median
  -0.1% against the oracle's and the retract
  count a median +0.0%.  Travel *distance* is a
  median +0.0%.  The retract count used to be
  the outlier here at +42.5%: `reduce_infill_retraction` was parsed, shipped
  enabled in all 56 fixture profiles, and read by nothing, so every travel that
  stays inside the part retracted when the oracle's did not.
  `RetractWhenCrossingPerimeters` is ported now and the median is what the table
  above says.  The column's *maximum* was the two support cases, and it came down
  with `Fill::connect_base_support` (finding 3): a support base of disconnected
  rungs makes the nozzle hop between them, and every hop was a retraction.
  `M2-P5` went from 1435 retractions to 585 against the oracle's 576; the maximum
  is now +40.0%.

  `needs_retraction`'s own two support-island skips were ported in the same
  stretch of work and are **not** what fixed it.  They were worth roughly half of
  that drop while the rungs were still disconnected -- which is how they were
  measured -- and once the base became a connected ladder, the travels they skip
  stopped existing.  On this corpus the branch is now reached 142 times on
  `M2-P5` and declines to skip every one of them, which is almost certainly what
  upstream does here too, given the oracle's own 576.  It is kept because it is
  upstream's code and a user can reach it; it is recorded here because a port
  whose only evidence was a measurement that no longer reproduces should say so.

  `AvoidCrossingPerimeters` is ported too (ledger wave 5), so what is left in
  the travel numbers is the wipe-on-loop behaviour and, on the support cases,
  the residual in finding 3.
* **A skirt on the wrong cases.**  We emit a `;TYPE:Skirt` block on the five
  Creality `*-P4` cases, where the oracle emits none, and on `M6-P6`, where
  both do — and there ours is 41.1 mm of filament short.  The harness has no
  skirt bucket, so this is invisible in the per-feature table.

### Where the harness works around the engine

* **One-sided feature buckets**, i.e. a bucket only one of the two files has:
  none.  A one-sided bucket has no delta, so it disappears from the
  per-feature table's medians and is only visible in that table's trailing
  rows; read those rows before concluding a feature "matches".
* **The layer count we report is the slicer-side tag count.**  All 56 cases
  carry a `layer count disagreement` warning: the G-code processor's
  `layers_times` still collapses to one layer, so `pipeline.rs` reports the
  number of layer-change tags instead.  The explanatory clause in that warning
  ("the exported G-code contains no Z moves") is **stale** — the files do now
  contain Z moves (268 `G1 Z` lines on `M1-P1` against the oracle's 206) and
  `distinct_layer_z` is a median
  +0.0% off.  Whatever now stops the processor
  from splitting layers is not that, and is unmeasured here.
* **We write the non-BBL spelling of the layer-change tag** (`;LAYER_CHANGE` /
  `;Z:`) even on BBL machine profiles, where Orca writes `; CHANGE_LAYER` /
  `; Z_HEIGHT:`.  The harness accepts either spelling, so this costs nothing
  measured, but it is a fidelity gap.

### What wave 6 fixed, and how that was checked

These were the top findings of the previous edition of this report.  They are
verified fixed by the same measurement that found them:

* **Closed extrusion loops are now closed.**  Counting wall-tagged extrusion
  runs whose last point is more than 0.5 mm from their first:

  | Case | Oracle open / total | Ours open / total | Previous edition |
  |---|---:|---:|---:|
  | M1-P1 | 0 / 199 | **0 / 199** | 199 / 199 |
  | M4-P1 | 0 / 400 | **0 / 400** | 400 / 400 |
  | M3-P1 | 8 / 555 | **4 / 551** | 549 / 549 |
  | M2-P1 | 8 / 403 | **10 / 405** | 405 / 405 |

  Fixes: `perimeter_generator/mod.rs` clipping closed contours with the
  closed-subject clipper overloads (`6f91c87`), and `seam_gap` resolved against
  the nozzle diameter in `gcode/export.rs::extrude_loop` (`599892d`).  The
  per-feature table now reads perimeters at a median
  +0.0% against the oracle.
* **Z moves are emitted** (`49d22e3`), so a Z ladder exists at all and can be
  compared; `max_layer_z` is a median +0.0% off.
* **Custom G-code templates render** (`f05f743`).  No case needs the
  blanked-template fallback any more and none carries that warning.  The
  printer's prime line is compared directly: the `custom` bucket now has both
  sides on 56 of 56 cases, at a median
  +0.0%.
* **Supports are generated** (`384b850`): `Print::object_generate_support_material`
  now runs the classic and organic generators instead of clearing the layers,
  and both support-enabled cases emit support and support-interface extrusions.
* **`Internal Bridge` is tagged separately** instead of folding into `Bridge`.

### How the findings compose

On `M1-P1` the per-feature filament accounting closes to the second decimal
(XY-moving extrusions only):

| Bucket | Oracle E | Our E | Δ |
|---|---:|---:|---:|
| brim | 0.00 mm | 35.33 mm | **+35.33 (finding 2)** |
| internal bridge | 38.57 mm | 37.72 mm | −0.85 |
| inner wall | 245.87 mm | 245.87 mm | +0.00 |
| outer wall | 240.99 mm | 240.99 mm | +0.00 |
| sparse infill | 467.31 mm | 467.26 mm | −0.05 |
| internal solid infill | 140.10 mm | 140.11 mm | +0.01 |
| top + bottom surface | 56.80 mm | 56.80 mm | +0.00 |
| **total** | | | **+34.44** |

and the case's reported filament delta is 1221.05 → 1255.49 mm = +34.44 mm.
The brim is the whole of it.

30 of 56 cases run long on filament for that reason.  The
26 that run short, worst first: `M1-F3` -0.1%, `M1-F4` -0.1%, `M1-F5` -0.1%, `M1-F6` -0.1%, `M1-F1` -0.1%, `M1-F2` -0.1%, `M7-P9` -0.0%, `M1-P4` -0.0%, `M10-P15` -0.0%, `M8-P10` -0.0%, `M10-P1` -0.0%, `M9-P12` -0.0%, `M7-P1` -0.0%, `M1-P17` -0.0%, `M9-P1` -0.0%, `M2-P1` -0.0%, `M2-P5` -0.0%, `M3-P1` -0.0%, `M2-P3` -0.0%, `M1-P19` -0.0%, `M3-P5` -0.0%, `M7-P8` -0.0%, `M3-P4` -0.0%, `M1-P1` -0.0%, `M1-P5` -0.0%, `M1-P21` -0.0%.  The two support
cases are finding 3; the two `M6-*` are the cases where our brim is *shorter*
than the oracle's; the rest are under half a percent.

## Time: read the deltas with care

* **What is compared, per printer.**  A BBL oracle prints `; model printing
  time`, the total minus the prepare stage (the start G-code's warm-up), and
  for the 51 BBL cases that is compared against our
  `print_time_seconds`, which is the same model time.  A non-BBL oracle -- the
  five Creality `*-P4` cases, Marlin flavour -- prints only the whole-file
  `; estimated printing time (normal mode)`, warm-up included, and those are
  compared against our `total_time_seconds`, the whole-file time (model plus
  prepare).  The harness picks the basis from the baseline's `time_source` and
  records it as `basis` in the result JSON.  On that basis the `*-P4` cases
  read `M1-P4` +0.05%, `M2-P4` -0.05%, `M3-P4` -0.03%, `M4-P4` +2.28%, `M5-P4` -0.14%.  Until the harness compared like with like they were set
  against our model time and ran short by the warm-up alone.
* **Estimator or exporter.**  `tests/acceptance/time_split.py` runs our
  `GCodeProcessor` over OrcaSlicer's *own* G-code (`est`: our estimate of their
  file against the time they printed in it) and our reported time against that
  (`exp`: exporter only, the instrument's bias cancels).  The BBL gap used to be
  the **estimator**: measured by hand at `0461bed`, BBL `est` median -1.411%
  (range -2.61% … +0.16%) against an `exp` median of only -0.132%.  It was pin
  drift — v2.3.2 discretises every `G2`/`G3` into `G1` segments (`1394a3ccf`,
  `72711231f`), where the originally pinned `process_G2_G3` planned one block
  capped by centripetal acceleration — and porting that discretisation closes
  it.  Measured by hand after the port: BBL `est` median **+0.037%** (range
  -0.16% … +0.17%), `exp` median -0.101%, 51 of 51 within 1%; `*-P4` `est`
  median -0.019%, `exp` median +0.155%.
* **What is left of `est` is the oracle header's own resolution.**  The header
  prints whole seconds, and 53 of the 56 cases now agree with the printed time
  to under one second.  The three that do not are `M5-P4` (7.2 s on 4496 s),
  `M2-P4` (1.7 s) and `M7-P8` (1.1 s).  The first two are Creality whole-file
  comparisons and were already there before the arc port, so whatever they are,
  they are not the arc handling.
* The `*-P4` cases were also sliced with the **wrong first-layer speed** until
  the harness began flattening profiles the way the oracle's bundle presets were
  built (`flatten_like_orca_bundle` in `acceptance_runner.py`).  The Ender 3 S1
  process sets `initial_layer_speed = "35%"` on a plain-number option, and
  `PrintConfigDef::handle_legacy` erases it on load.  In an `inherits` chain that
  leaves the parent's 15 mm/s; in the flat user preset the oracle was sliced from
  it leaves the default, 30 -- which is what the oracle's own config footer says.
  Measured on one pinned binary, only the five `*-P4` cases moved, time only,
  and three of the five moved *away* from the oracle (`M1-P4` -1.20% -> -1.54%,
  `M3-P4` -0.82% -> -1.03%, `M4-P4` -0.22% -> -0.69%; `M2-P4` and `M5-P4` moved
  toward it).  The short Ender time that exposed was the comparison basis
  (model time against a whole-file oracle), not the estimator; see the first
  bullet.



## Per-case results (all 56)

`filament mm` / `time s` are oracle → ours.  The time is Orca's `model printing time` against our model time where the flavour prints one (all BBL cases), and its whole-file `estimated printing time` against our whole-file time otherwise (the five `*-P4` Creality cases) — see *Time* below.

| Case | Layers (oracle/ours) | Filament mm (oracle/ours) | Δ filament | Time s (oracle/ours) | Δ time | Extrusion path Δ | Travel dist Δ |
|---|---|---|---:|---|---:|---:|---:|
| M1-F1 | 100/100 | 1185.46/1184.63 | -0.1% | 547/549 | +0.28% | -0.1% | +3.9% |
| M1-F2 | 100/100 | 480.27/479.95 | -0.1% | 548/550 | +0.32% | -0.1% | +3.9% |
| M1-F3 | 100/100 | 1221.91/1221.05 | -0.1% | 681/682 | +0.18% | -0.1% | +3.9% |
| M1-F4 | 100/100 | 1221.91/1221.05 | -0.1% | 554/556 | +0.30% | -0.1% | +3.9% |
| M1-F5 | 100/100 | 1221.91/1221.05 | -0.1% | 548/549 | +0.24% | -0.1% | +3.9% |
| M1-F6 | 100/100 | 1221.91/1221.05 | -0.1% | 901/902 | +0.12% | -0.1% | +3.9% |
| M1-P1 | 100/100 | 1221.05/1221.05 | -0.0% | 549/549 | +0.06% | +0.0% | -0.0% |
| M1-P2 | 200/200 | 1235.98/1235.98 | +0.0% | 1032/1032 | +0.02% | +0.0% | +0.0% |
| M1-P3 | 100/100 | 2033.66/2033.66 | +0.0% | 766/766 | +0.03% | +0.0% | -0.1% |
| M1-P4 | 100/100 | 1330.59/1330.53 | -0.0% | 1414/1415 | +0.05% | -0.0% | +0.4% |
| M1-P5 | 100/100 | 1221.05/1221.05 | -0.0% | 549/549 | +0.06% | +0.0% | -0.0% |
| M1-P17 | 100/100 | 2024.37/2024.37 | -0.0% | 816/816 | +0.03% | -0.0% | -0.2% |
| M1-P18 | 100/100 | 1567.27/1567.27 | +0.0% | 612/612 | -0.02% | +0.0% | -0.1% |
| M1-P19 | 100/100 | 1937.87/1937.87 | -0.0% | 748/749 | +0.08% | +0.0% | -0.0% |
| M1-P20 | 100/100 | 2076.99/2076.99 | +0.0% | 606/607 | +0.11% | +0.0% | -0.0% |
| M1-P21 | 100/100 | 2054.53/2054.53 | -0.0% | 595/595 | +0.01% | +0.0% | -0.0% |
| M2-P1 | 200/200 | 2751.89/2751.88 | -0.0% | 1274/1275 | +0.05% | -0.0% | +0.1% |
| M2-P2 | 400/400 | 2784.72/2784.90 | +0.0% | 2261/2262 | +0.04% | +0.0% | +0.6% |
| M2-P3 | 200/200 | 4722.15/4722.15 | -0.0% | 1866/1866 | +0.01% | -0.0% | -0.2% |
| M2-P4 | 200/200 | 3023.48/3023.67 | +0.0% | 3213/3211 | -0.05% | +0.0% | -0.2% |
| M2-P5 | 290/290 | 3950.82/3950.81 | -0.0% | 1495/1496 | +0.04% | -0.0% | -0.0% |
| M3-P1 | 150/150 | 1505.16/1505.16 | -0.0% | 851/851 | +0.01% | +0.0% | -0.0% |
| M3-P2 | 300/300 | 1542.23/1542.26 | +0.0% | 1609/1609 | +0.01% | +0.0% | -0.1% |
| M3-P3 | 150/150 | 2142.98/2142.98 | +0.0% | 1035/1035 | +0.05% | +0.0% | -0.0% |
| M3-P4 | 150/150 | 1651.59/1651.59 | -0.0% | 2067/2066 | -0.03% | -0.0% | +0.0% |
| M3-P5 | 237/237 | 2189.84/2189.84 | -0.0% | 952/953 | +0.09% | +0.0% | -0.0% |
| M4-P1 | 200/200 | 1645.06/1645.09 | +0.0% | 924/925 | +0.08% | +0.0% | +0.0% |
| M4-P2 | 400/400 | 1708.98/1709.01 | +0.0% | 1830/1831 | +0.03% | +0.0% | +0.0% |
| M4-P3 | 200/200 | 1645.06/1645.09 | +0.0% | 924/925 | +0.08% | +0.0% | +0.0% |
| M4-P4 | 200/200 | 1669.20/1669.20 | +0.0% | 1291/1320 | +2.28% | +0.0% | +71.7% |
| M4-P5 | 200/200 | 1645.06/1645.09 | +0.0% | 924/925 | +0.08% | +0.0% | +0.0% |
| M5-P1 | 125/125 | 4020.86/4020.88 | +0.0% | 1359/1359 | +0.01% | +0.0% | -0.5% |
| M5-P2 | 250/250 | 3942.53/3942.54 | +0.0% | 2250/2251 | +0.03% | +0.0% | +0.2% |
| M5-P3 | 125/125 | 6405.89/6405.89 | +0.0% | 2319/2320 | +0.03% | +0.0% | -0.3% |
| M5-P4 | 125/125 | 4686.96/4686.96 | +0.0% | 4496/4490 | -0.14% | -0.0% | +0.2% |
| M5-P5 | 125/125 | 4020.86/4020.88 | +0.0% | 1359/1359 | +0.01% | +0.0% | -0.5% |
| M5-P19 | 125/125 | 5741.40/5741.40 | +0.0% | 2170/2170 | +0.00% | -0.0% | -0.1% |
| M5-P21 | 125/125 | 6486.49/6488.82 | +0.0% | 1864/1868 | +0.19% | +0.0% | +0.7% |
| M6-P1 | 300/300 | 1142.53/1142.53 | +0.0% | 1368/1368 | -0.01% | -0.0% | +0.0% |
| M6-P6 | 300/300 | 1153.43/1153.43 | +0.0% | 1374/1374 | +0.02% | -0.0% | +0.0% |
| M6-P7 | 300/300 | 1148.75/1148.75 | +0.0% | 1371/1371 | +0.02% | -0.0% | +0.0% |
| M7-P1 | 125/125 | 1075.94/1075.94 | -0.0% | 633/633 | +0.01% | -0.0% | -0.4% |
| M7-P8 | 125/125 | 1111.82/1111.82 | -0.0% | 653/649 | -0.59% | +0.0% | -3.5% |
| M7-P9 | 125/125 | 1123.21/1123.05 | -0.0% | 691/695 | +0.57% | -0.0% | +1.2% |
| M8-P1 | 200/200 | 3209.63/3209.63 | +0.0% | 1168/1168 | +0.03% | +0.0% | -0.0% |
| M8-P10 | 201/201 | 765.82/765.81 | -0.0% | 869/870 | +0.09% | -0.0% | +1.8% |
| M9-P1 | 15/15 | 1326.48/1326.48 | -0.0% | 371/371 | -0.02% | +0.0% | -0.4% |
| M9-P11 | 15/15 | 1326.61/1326.61 | +0.0% | 380/380 | -0.01% | +0.0% | -0.4% |
| M9-P12 | 15/15 | 1321.53/1321.52 | -0.0% | 714/712 | -0.34% | -0.0% | -2.3% |
| M10-P1 | 60/60 | 638.67/638.67 | -0.0% | 322/323 | +0.17% | +0.0% | +0.5% |
| M10-P13 | 60/60 | 638.68/638.68 | +0.0% | 323/323 | +0.09% | +0.0% | -0.4% |
| M10-P14 | 60/60 | 638.68/638.68 | +0.0% | 322/323 | +0.20% | +0.0% | +0.4% |
| M10-P15 | 60/60 | 715.64/715.61 | -0.0% | 306/306 | -0.01% | -0.0% | +0.4% |
| M11-P1 | 110/110 | 629.76/629.76 | +0.0% | 681/681 | +0.04% | +0.0% | +0.1% |
| M11-P16 | 110/110 | 629.76/629.76 | +0.0% | 681/681 | +0.04% | +0.0% | +0.1% |
| M12-P1 | 110/110 | 776.17/776.17 | +0.0% | 756/756 | +0.05% | +0.0% | -0.0% |

## Per-feature extruding path length, all 56 cases

Feature buckets come from the `; FEATURE:` tags in the oracle and the `;TYPE:` tags in ours — the same label vocabulary written with the BBL and non-BBL spelling of the same reserved tag.  Only extruding XY moves count; G2/G3 contribute their arc length.

| Bucket | Cases with both | Median Δ | Min Δ | Max Δ |
|---|---:|---:|---:|---:|
| brim | 11 | +0.0% | +0.0% | +0.0% |
| custom | 56 | +0.0% | +0.0% | +0.0% |
| gap_infill | 11 | +0.0% | -0.0% | +0.0% |
| perimeters | 56 | +0.0% | -0.0% | +0.0% |
| solid_surface | 51 | +0.0% | -0.0% | +0.0% |
| sparse_infill | 50 | +0.0% | -0.2% | +0.1% |
| support | 2 | +0.0% | +0.0% | +0.0% |
| support_interface | 2 | +0.0% | -0.0% | +0.0% |

## Move statistics and totals, all 56 cases

| Metric | n | Median Δ | Min Δ | Max Δ |
|---|---:|---:|---:|---:|
| direction_changes_30deg | 56 | -0.0% | -1.9% | +2.7% |
| distinct_layer_z | 56 | +0.0% | -0.5% | +0.0% |
| extruded_e_mm | 56 | +0.0% | -0.1% | +0.0% |
| extruding_move_count | 112 | +0.0% | -1.6% | +0.7% |
| extrusion_path_mm | 56 | +0.0% | -0.1% | +0.0% |
| layer_change_tags | 56 | +0.0% | +0.0% | +0.0% |
| max_layer_z | 56 | +0.0% | +0.0% | +0.0% |
| retract_count | 56 | +0.0% | -4.2% | +40.0% |
| travel_distance_mm | 56 | +0.0% | -3.5% | +71.7% |
| travel_move_count | 56 | -0.1% | -19.3% | +3.0% |

## Subset deep dive

### M1-P1

| Bucket | Oracle path mm | Our path mm | Δ |
|---|---:|---:|---:|
| custom | 463.0 | 463.0 | +0.0% |
| perimeters | 15229.6 | 15229.6 | +0.0% |
| solid_surface | 6981.4 | 6981.4 | +0.0% |
| sparse_infill | 14088.1 | 14088.1 | +0.0% |

| Metric | Oracle | Ours | Δ |
|---|---:|---:|---:|
| distinct_layer_z | 99.00 | 99.00 | +0.0% |
| extruded_e_mm | 1221.05 | 1221.05 | +0.0% |
| extruding_move_count | 6216.00 | 6216.00 | +0.0% |
| extrusion_path_mm | 36762.09 | 36762.09 | +0.0% |
| layer_change_tags | 100.00 | 100.00 | +0.0% |
| max_layer_z | 19.80 | 19.80 | +0.0% |
| direction_changes_30deg | 5546.00 | 5543.00 | -0.1% |
| extruding_move_count | 6216.00 | 6216.00 | +0.0% |
| retract_count | 201.00 | 201.00 | +0.0% |
| travel_distance_mm | 7696.74 | 7695.78 | -0.0% |
| travel_move_count | 818.00 | 817.00 | -0.1% |
| layer Z ladder | 100 Z values | 100 Z values | — |

### M4-P1

| Bucket | Oracle path mm | Our path mm | Δ |
|---|---:|---:|---:|
| custom | 463.0 | 463.0 | +0.0% |
| gap_infill | 17984.0 | 17984.1 | +0.0% |
| perimeters | 36149.1 | 36149.1 | +0.0% |

| Metric | Oracle | Ours | Δ |
|---|---:|---:|---:|
| distinct_layer_z | 199.00 | 199.00 | +0.0% |
| extruded_e_mm | 1645.06 | 1645.09 | +0.0% |
| extruding_move_count | 30021.00 | 30216.00 | +0.6% |
| extrusion_path_mm | 54596.11 | 54596.16 | +0.0% |
| layer_change_tags | 200.00 | 200.00 | +0.0% |
| max_layer_z | 39.80 | 39.80 | +0.0% |
| direction_changes_30deg | 1260.00 | 1260.00 | +0.0% |
| extruding_move_count | 30021.00 | 30216.00 | +0.6% |
| retract_count | 402.00 | 402.00 | +0.0% |
| travel_distance_mm | 15948.71 | 15948.81 | +0.0% |
| travel_move_count | 1692.00 | 1689.00 | -0.2% |
| layer Z ladder | 200 Z values | 200 Z values | — |

### M3-P1

| Bucket | Oracle path mm | Our path mm | Δ |
|---|---:|---:|---:|
| custom | 463.0 | 463.0 | +0.0% |
| perimeters | 23975.1 | 23975.1 | +0.0% |
| solid_surface | 8557.6 | 8557.6 | +0.0% |
| sparse_infill | 12795.3 | 12795.3 | +0.0% |

| Metric | Oracle | Ours | Δ |
|---|---:|---:|---:|
| distinct_layer_z | 149.00 | 149.00 | +0.0% |
| extruded_e_mm | 1505.16 | 1505.16 | -0.0% |
| extruding_move_count | 8843.00 | 8845.00 | +0.0% |
| extrusion_path_mm | 45790.98 | 45790.99 | +0.0% |
| layer_change_tags | 150.00 | 150.00 | +0.0% |
| max_layer_z | 29.80 | 29.80 | +0.0% |
| direction_changes_30deg | 9403.00 | 9404.00 | +0.0% |
| extruding_move_count | 8843.00 | 8845.00 | +0.0% |
| retract_count | 552.00 | 552.00 | +0.0% |
| travel_distance_mm | 17018.85 | 17016.85 | -0.0% |
| travel_move_count | 2038.00 | 2037.00 | -0.0% |
| layer Z ladder | 150 Z values | 150 Z values | — |

### M2-P1

| Bucket | Oracle path mm | Our path mm | Δ |
|---|---:|---:|---:|
| custom | 463.0 | 463.0 | +0.0% |
| perimeters | 33967.7 | 33967.7 | +0.0% |
| solid_surface | 17717.5 | 17717.5 | -0.0% |
| sparse_infill | 31458.8 | 31458.8 | -0.0% |

| Metric | Oracle | Ours | Δ |
|---|---:|---:|---:|
| distinct_layer_z | 199.00 | 199.00 | +0.0% |
| extruded_e_mm | 2751.89 | 2751.88 | -0.0% |
| extruding_move_count | 14791.00 | 14792.00 | +0.0% |
| extrusion_path_mm | 83607.03 | 83607.01 | -0.0% |
| layer_change_tags | 200.00 | 200.00 | +0.0% |
| max_layer_z | 39.80 | 39.80 | +0.0% |
| direction_changes_30deg | 12930.00 | 12933.00 | +0.0% |
| extruding_move_count | 14791.00 | 14792.00 | +0.0% |
| retract_count | 400.00 | 401.00 | +0.2% |
| travel_distance_mm | 12267.24 | 12275.89 | +0.1% |
| travel_move_count | 1730.00 | 1735.00 | +0.3% |
| layer Z ladder | 200 Z values | 200 Z values | — |


## What was NOT measured

* **Byte-level or geometric equality of toolpaths.**  Only lengths, counts and
  feature attribution were compared; two files can agree on both and still lay
  the paths in a different order or place seams differently.  Seam *placement*
  in particular is untested here.
* **Per-layer comparison.**  Every metric in this report is a whole-file
  aggregate.  The tier-2 walker carries a layer index, but nothing aligns our
  layer boundaries with the oracle's, so only the layer-change tag counts and
  the Z ladders themselves are compared.  (The alignment is now possible — the
  Z ladder exists on both sides — it is simply not implemented.)
* **The start and end G-code themselves.**  They render now, and the prime
  line's extrusion is compared, but bed/nozzle temperature sequencing, purge
  volume, first-layer flow, `M73` progress and timelapse blocks are not.
* **Skirt.**  The tier-2 walker has no skirt bucket, so the `;TYPE:Skirt` /
  `; FEATURE: Skirt` extrusions are counted in the totals but not attributed.
* **Multi-material / multi-extruder.**  Every fixture is single-filament; tool
  ordering and the wipe tower are ledger `todo`/`partial` and unexercised.
* **Bounding box against the oracle.**  Orca does not print the model bounding
  box, so the `bounding_box` field of the CLI's JSON is reported but only
  self-checked against the STL (e.g. M1 = 20.0 × 20.0 × 20.0 mm); it is not
  cross-validated against the ground truth.
* **The `warnings[]` contents** beyond the counts.  Every case currently
  carries exactly one, the `layer count disagreement` described above.
* **Stealth-mode time**, `filament used [g]` against a per-filament density
  table other than the one the profile carries, and cost.


