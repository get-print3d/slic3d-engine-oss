# Features that do not run

A ported subsystem can compile, pass every test it has, and never execute. It has
happened five times in this project:

1. **Both support generators** were complete and unit-tested while the pipeline step that
   should call them was a stub that only cleared the layers. Every print came out with no
   support.
2. **`CoolingBuffer` and `SpiralVase`** were ported but never added to the export filter
   chain, which also left the pressure equalizer they feed inert in production while it
   passed its own tests.
3. **Twelve scarf-seam options** parsed and validated with no consumer at all.
4. **`FillAdaptive` and `Lightning`** were tested against hand-built inputs; the caller
   never built those inputs, so they emitted nothing.
5. **Pressure advance** is emitted only from a branch `_do_export` makes structurally
   unreachable on a single-extruder print. Its test drove the function directly, so it
   never noticed the function is never called.

Each was found by accident, waves later. The shape is always the same: **it compiles, its
tests are green, and it does not run.** A unit test cannot catch this by construction,
because the test is the one caller that is guaranteed to exist.

`tools/option_audit.py` catches the narrowest version of the problem — a config key no
source file so much as mentions — and it reported *every one* of the options above as
consumed. `tests/reachability/run_reachability.py` is the general check: it slices real
models through the real CLI and looks for the feature's fingerprint in the emitted
G-code.

---

## How to run it

```
python tests/reachability/run_reachability.py            # the CI gate
python tests/reachability/run_reachability.py --verbose  # + every measurement
python tests/reachability/run_reachability.py --only spiral_vase,brim
python tests/reachability/run_reachability.py --no-build  # reuse target/release/slic3d
python tests/reachability/run_reachability.py --keep DIR  # keep the slices to look at
```

A full run is 26 features and 52 slices, 10-25 seconds after the build depending on how
busy the machine is. It builds
`slic3d --release` itself unless you pass `--no-build`, and drives that binary with
absolute paths, so what it measures is the production path and not a test harness's idea
of it.

### When it fails

Three different failures, and they want three different responses.

| Verdict | What it means | What to do |
|---|---|---|
| `MISSING` where `PRESENT` was expected | something that used to reach the G-code no longer does | Find the caller. The matrix entry's `module` field says where to start. **Do not relax the signature.** |
| `PRESENT` where `MISSING` was expected | someone fixed it | `--write-expected`, and move its row out of the findings table below |
| `NOT-FALSIFIABLE` | the signature reads the same with the feature off, so it measures nothing | a defect in the harness, not the engine. Replace the signature. |

To accept a new `MISSING` as triaged debt:

```
python tests/reachability/run_reachability.py --write-expected
```

and add a row to **Findings** below naming the module that owes the fix. The gate checks
for that row: an expected `MISSING` with no written owner fails the build, on the same
principle as `docs/OPTIONS.md` — accepted breakage needs a name against it, or it is just
a silent bug with a rubber stamp.

### Adding a feature

Append an entry to `tests/reachability/matrix.json` with an `on` overlay, an `off`
control, a model from `tests/fixtures/accuracy_validation/` that genuinely exercises it,
and a signature built from a metric in `tests/reachability/gcode_metrics.py` (add one if
none fits). Run with `--verbose` and check **both** halves: the `on` predicate must hold
and the `off` predicate must hold. Then `--write-expected`.

The accuracy fixtures are pinned to the OrcaSlicer ground truth and are never edited. The
runner resolves each profile's `inherits` chain the way `pipeline::load_profile_chain`
does and applies the overlay to the flattened result in a scratch directory, so a new
case costs a few lines of JSON and no new fixture files. (Flattening rather than checking
in a derived profile is forced by the format: `inherits` names a *sibling* file, so a
derived profile can only live in the directory it derives from.)

---

## What a signature is, and why the control is not optional

Every entry names one metric and two predicates:

```json
"signature": {
  "metric": {"name": "role_moves", "role": "Brim"},
  "on":  "> 0",
  "off": "== 0"
}
```

Both are checked on every run. The `off` half is the whole value of the measurement: a
signature that reads the same with the feature disabled proves nothing, and the harness
reports `NOT-FALSIFIABLE` rather than quietly counting it as a pass. If you hit that, you
have not found the feature's fingerprint yet.

That is not hypothetical. The first attempt at the seam-position signature measured the
seam's rear-band share on the 20 mm cube, where `seam_position = back` scored 1.00 —
and so did `aligned`, because on a cube every mode lands on a corner and one corner is as
rear as another. It read like a pass and measured nothing. The case now uses
`M4_thin_wall_cylinder.stl`, which has no corner for a placer to prefer: `back` scores
1.00 and `aligned` scores 0.00.

Some features have no absolute fingerprint but a solid relative one — a pattern change
that alters path length, a style selector that dispatches to a different generator. Those
use a `ratio` (on ÷ off) predicate, and their control is a *different* implementation
rather than nothing, which is stated in the entry's `control_note`. They are falsifiable
by construction: a feature that failed to dispatch would leave the ratio at 1.

---

## What the matrix covers

35 features, all measured against the emitted G-code of a real slice.

| Feature | Signature | Model |
|---|---|---|
| `brim` | a `Brim` extrusion block exists | 20 mm cube |
| `skirt` | a `Skirt` extrusion block exists | 20 mm cube |
| `support_classic` | `Support` extrusions with `normal(auto)` | overhang shelves |
| `support_base_connected` | at least 12% of the `Support` length runs perpendicular to the rungs (connector jogs, boundary lines and caps); the base flange alone reaches 7.8% | overhang shelves |
| `support_tree` | `Support` extrusions with `tree(auto)` | overhang shelves |
| `support_style_dispatch` | classic interpolates support-only Z levels; organic does not | overhang shelves |
| `ironing` | an `Ironing` extrusion block exists | 20 mm cube |
| `gap_fill_target` | `Gap infill` path length exists at all | dome |
| `fuzzy_skin` | outer-wall move count explodes (400 → ~11 000) | 20 mm cube |
| `fuzzy_skin_noise_perlin` | 2.4% of fuzzed wall points stray further than the thickness (OrcaSlicer 2.3.2: 2.3%); `classic` never does | 20 mm cube |
| `fuzzy_skin_noise_billow` | 5.0% beyond the thickness (OrcaSlicer: 5.2%) against `classic`'s 0 | 20 mm cube |
| `fuzzy_skin_noise_ridgedmulti` | 1.2% beyond the thickness (OrcaSlicer: 1.1%) against `classic`'s 0 | 20 mm cube |
| `fuzzy_skin_noise_voronoi` | 19% of neighbouring points share one offset, the cell-constant signature (OrcaSlicer: 19.3%); `classic` 0.4% | 20 mm cube |
| `arc_fitting` | extruding `G2`/`G3` moves exist (≈9 300 on, 0 off) | thin-wall cylinder |
| `spiral_vase` | wall moves that change Z as they extrude (10 532 of them) | solid vase cylinder |
| `scarf_seam` | wall moves that change Z as they extrude (1 584, at the seams) | 20 mm cube |
| `infill_adaptive` | 28% of sparse infill runs at 60°, the octree cube diagonal | 20 mm cube |
| `infill_lightning` | 76% of sparse infill sits in the top third of layers | 20 mm cube |
| `infill_concentric` | median infill segment 11.8 mm against grid's 3.8 | 20 mm cube |
| `bridging` | `Bridge` moves commanded at the configured `bridge_speed` | bridge pillars |
| `overhang_speed` | `Overhang wall` moves commanded at the configured bucket speed | overhang shelves |
| `extra_perimeters_on_overhangs` | `Overhang wall` path length, on ÷ off ≈ 7.5 | overhang shelves |
| `cooling_fan_speed` | `M106 S51`, i.e. the configured 20% | 20 mm cube |
| `cooling_slowdown` | infill feedrate floors at `slow_down_min_speed` | 20 mm cube |
| `pressure_equalizer` | bare `G1 F` re-rating lines at a whole mm/s, on ÷ off ≈ 11 | 20 mm cube |
| `reduce_infill_retraction` | retract count, on ÷ off ≈ 0.73 | 20 mm cube |
| `wipe` | `;WIPE_START` blocks exist | 20 mm cube |
| `retraction_override` | the filament's 2.0 mm beats the printer's 0.8 mm | 20 mm cube |
| `seam_position_back` | every outer-wall loop starts in the rear band | thin-wall cylinder |
| `seam_position_random` | some loop starts land in the rear band; aligned puts none there | thin-wall cylinder |
| `pressure_advance` | an `M900` line exists | 20 mm cube |
| `flow_ratios` | outer-wall E, gate on ÷ gate off with `outer_wall_flow_ratio = 0.5` both sides = 0.500 | 20 mm cube |
| `role_jerk` | `M205 X4 Y4` lines (99 on, 0 off) with `default_jerk = 9` both sides | 20 mm cube |
| `resonance_avoidance` | outer-wall moves commanded at `min_resonance_avoidance_speed` = 23 mm/s (400 on, 0 off) | 20 mm cube |
| `wipe_before_external_loop` | "move inwards before retraction/seam" moves (99 on, 0 off) | 20 mm cube |
| `small_area_infill_flow_compensation` | "Old Flow Value" move comments (566 / 0) | 20 mm cube |
| `single_loop_draft_shield` | `Skirt` path length under a draft shield, on ÷ off = 0.331 | 20 mm cube |
| `small_perimeter_threshold` | outer-wall moves at `small_perimeter_speed` = 17 mm/s (19 347 on, 0 off) | thin-wall cylinder |
| `wipe_tower_bbl` | `Prime tower` moves on a two-filament P1S print (3501 with `enable_prime_tower`, 0 without) | two 20 mm cubes, one per filament |
| `wipe_tower2_semm` | `Prime tower` moves on a two-filament single-extruder multi-material Ender-3 S1 print (4607 on, 0 off) | two 20 mm cubes, one per filament |
| `printer_structure_i3` | retract count with travel retraction suppressed, i3 ÷ core-XY = 1.64 (510 / 311) | 20 mm cube |
| `timelapse_template` | `; SKIPTYPE: timelapse` lines, i.e. the rendered `time_lapse_gcode` (100 on, 0 with the template blanked) | 20 mm cube |
| `second_layer_nozzle_temperature` | the one `M104 S215 ; set nozzle temperature` of the first-to-second-layer transition (1 on, 0 with the two temperatures equal) | 20 mm cube |

All six historical failures are in that list, and each would be caught if reintroduced:
supports (1) by `support_classic` / `support_tree`; the export filter chain (2) by
`spiral_vase`, `cooling_slowdown`, `cooling_fan_speed` and `pressure_equalizer`; the
scarf options (3) by `scarf_seam`; the adaptive fills (4) by `infill_adaptive` and
`infill_lightning`; pressure advance (5) by `pressure_advance`; `BridgeDetector` (6) by `extra_perimeters_on_overhangs`, whose only reachable
caller it is.

`extra_perimeters_on_overhangs` is the one row here that was added *after* the defect it
guards, and it is worth saying what it would and would not have caught. The option was
always reachable — the extra loops were laid, the ratio would have read well above 3 —
so this row on its own would have reported `PRESENT` throughout. What was missing was the
skip test inside it: the loops were laid over a bridgeable span that should have been left
to bridge. `bridging` covers the other half, on a model where that span is the whole
feature. Two rows, neither sufficient alone.

---

## Findings

No open findings.

### Fixed: `pressure_advance` (was MISSING)

The row read `MISSING` because OrcaSlicer at the pinned commit writes no `M900` of its
own on a single-filament print: every `set_pressure_advance` call site sat behind the
tower, the calibration pattern or a `need_toolchange` that `init_extruder` had already
made false, and no fixture profile carried a `filament_start_gcode` template with one.

It reads `PRESENT` (1 on, 0 off) since two commits:

* `2ee379b` ports OrcaSlicer 2.3.2's initial-filament block (upstream `664a34f12` and
  `c2c796ef2`, "Fix initial filament loading"): on a Bambu Lab printer `_do_export` now
  writes the initial filament's pressure advance itself, `M900 K.. L1000 M10`, right
  after its `filament_start_gcode`.
* `1d0656b` sets `Print::is_BBL_printer` from `printer_model`, so the P1S base of this
  row is a Bambu Lab printer and takes that branch.

The template route still works as described before
(`gcode::export::tests::pressure_advance_reaches_the_file_through_the_template`), and
its caution stands: write `{if enable_pressure_advance[0]}`, not
`{if enable_pressure_advance == 1}`, which does not render upstream either.

---

## Limits — read these before trusting a verdict

* **A `MISSING` verdict has three possible causes**, in this order of likelihood: the
  feature does not run; the overlay does not actually enable it; the model does not
  exercise it. Every entry carries a `model_note` for exactly that reason —
  `overhang_speed` on a cube would read `MISSING` for an entirely honest reason, which is
  why it runs on `M2_overhang_shelves.stl`.
* **A `MISSING` feature's signature cannot be verified falsifiable.** Both halves read the
  same because the feature never fires either way, so its `off` predicate holds
  trivially until the feature starts working.
* **`PRESENT` means "it ran", not "it is correct".** This harness is orthogonal to
  `docs/ACCURACY.md`, which is the one that says whether what ran matches OrcaSlicer. A
  generator can be reachable and wrong; the accuracy corpus is where that shows up. In
  particular the pattern-dispatch cases (`infill_adaptive`, `infill_lightning`,
  `infill_concentric`) prove that the selector reaches a different generator that emits
  something distinctive — not that the geometry is right.
* **Arc fitting's control writes `G3`s, and that is upstream's.** With
  `enable_arc_fitting = 0` the exporter still emits 199 `G2`/`G3` moves on the cylinder
  body (plus 8 in the P1S start template). None of them extrudes: each is the
  `G17` / `G3 Z.. I.. J.. P1` spiral lift written once per layer change, because
  `z_hop_types = Auto Lift` is forced to `LiftType::SpiralLift` there (GCode.cpp:5211-5212,
  emitted by `GCodeWriter::_spiral_travel_to_z`, GCodeWriter.cpp:695-713), with no
  `enable_arc_fitting` guard. They read as `Gap infill` only because a travel inherits
  the last `;TYPE:` tag and gap fill is the cylinder's last extrusion on every layer.
  The oracle `M4-P1` file has the same 207 non-extruding `G2`/`G3`. The per-layer lift
  is pinned by `only_the_layer_change_spiral_lifts_under_auto_z_hop`
  (`gcode/export/tests.rs`); the signature counts *extruding* arcs, so it is a clean
  `on > 0` / `off == 0`. **Closed.** This bullet used to record that `M10-P13`
  (`enable_arc_fitting = 0`) has no spiral-lift `G3` at all -- each layer change there is
  a 13-segment `G1` helix, where this port wrote 59 `G3`s -- and called it an unexplained
  oracle-build difference, because no code at the *old* pin (`05533a7fd3`) linearises that
  lift. It was not a build difference. `f9d551929` ("Scale emulated spiral Z-hop segments
  based on slicing resolution") is in `v2.3.2`, the release that wrote the oracle, and the
  port now has it: with arc fitting off the lift is a helix of
  `clamp(round(16 * 0.01 / resolution), 4, 24)` linear segments, which is 13 at the
  `resolution` default. `M10-P13`'s helix is byte-identical to the ground truth.
  Two further gaps surfaced on the way and are also closed: the helix's *starting phase*
  and the `G3` branch's `I`/`J` were both wrong, because the layer-change lift goes
  through `GCodeWriter::eager_lift` (`21399999f`), which pins the spiral's centre a radius
  to the right rather than perpendicular to the next travel -- `M10-P14` now writes the
  oracle's `G3 Z.8 I1.217 J0 P1  F30000` at every layer change. See
  `docs/PIN_V232_DELTA.md` items 2 and 3.
* **Fuzzy skin is deterministic, as of the `BridgeDetector`/fuzzy-skin pass.** It was
  not: two consecutive runs of the identical profile gave 11 185 and 11 172 outer-wall
  moves, and filament totals of 1197.23 vs 1197.00 mm. The generator now seeds its own
  stream from the config, the slice Z and the run's geometry, where upstream seeds
  `mt19937` from `std::random_device`; repeated runs are byte-identical G-code. That is a
  deliberate divergence from upstream and is recorded as one in `docs/LEDGER.md`.
* **One machine, one nozzle.** Every case runs on `Bambu_Lab_P1S_0.4_nozzle` with the
  BBL 0.20 mm standard process. Anything that only fires on another flavour — the Marlin
  paths the five Creality `*-P4` accuracy cases cover — is out of this matrix's reach.
  Adding a second `base` entry is the way in. (`printer_structure = i3` is not flavour
  bound: `printer_structure_i3` sets it as a machine overlay on the P1S.)

### Features deliberately not covered, and why

* **`seam_position = aligned` and `= nearest`.** Both are used as *controls* above, so a
  total failure of the seam placer would surface, but neither has a signature of its own.
  Aligned would need a seam-stacking measurement (spread of loop start points across
  layers) that nothing here computes yet; nearest has no fingerprint distinguishable from
  "wherever the previous move ended".
* **Bridge *detection* on its own.** A bridge cannot be switched off, so there is no
  control for "the slicer noticed the span". The `bridging` case measures detection and
  `bridge_speed` together: `Bridge`-tagged moves commanded at 15 mm/s exist only if both
  worked. A regression that stopped tagging bridges would show up; one that tagged them
  and ignored `bridge_speed` would too; one that mistagged a non-bridge as a bridge would
  not.
* **Everything in `docs/OPTIONS.md`'s "unwired" list** -- one option now, `nozzle_height`.
  It is known not to be consumed and the option audit already gates it, so a row here
  would be an expected-`MISSING` carrying no information. The list was 29 long when this
  bullet was written; most of what left it earned a row here on the way out, because an
  option leaving the audit's baseline is the moment to ask whether it does.
* **Sequential printing.** Not yet ported, so there is nothing to fingerprint. An
  earlier version of this bullet called it and multi-material out of scope under
  AGENTS.md rule 5; that was a misreading -- rule 5 excludes MMU *painting*, not the
  wipe tower or `print_sequence = by object`. The wipe tower has its two rows above
  (`wipe_tower_bbl`, `wipe_tower2_semm`); they slice through the CLI's multi-material
  flags (`extra_models`, `extra_filaments` and `cli_args` in `matrix.json`).

---

## Why Python and not a Rust integration test

The check has to run the *shipped* path. A `#[test]` in `crates/slic3r-core/tests/` would
call `pipeline::slice_to_gcode` in-process, which is one call short of what a user runs
and — more to the point — is the same shape of mistake the harness exists to catch: a
test that constructs its own caller. Driving `target/release/slic3d` with an absolute
path measures the binary.

It also lets this tool be the sibling of `tools/option_audit.py` in form as well as
purpose: a checked-in expected state, a non-zero exit when reality differs, and a failure
message that says what to do. The two run in the same seconds-long CI job class and read
the same way.
