# Pin bump 05533a7fd3 -> v2.3.2: the delta audit

`third_party/OrcaSlicer` was pinned at `05533a7fd3`, a `2.3.1-beta-2277` development
commit. **Every one of the 56 ground-truth G-code files in `tests/fixtures` was written by
the OrcaSlicer 2.3.2 release**, and the OrcaSlicer that `tools/orca_oracle.py` drives on
this machine is 2.3.2. The pin was 990 commits behind the `v2.3.2` tag (the pin is an
ancestor of it). The port was therefore being written against one slicer and graded
against another, and every unexplained residual had two possible causes.

The pin is now `v2.3.2` (`c724a3f5f51c52336624b689e846c8fbc943a912`). Source and oracle
agree.

```
git -C third_party/OrcaSlicer diff --stat 05533a7fd3 v2.3.2 -- src/libslic3r
108 files changed, 5880 insertions(+), 3204 deletions(-)
```

This document is the file-by-file risk list for that bump. It is ordered by **risk to
output fidelity**, not by diff size: a 4-line change to a speed calculation outranks a
1145-line refactor of a code path we never reach.

## How to read the status column

| Status | Meaning |
|---|---|
| **PORTED** | the v2.3.2 behaviour is in the Rust tree as of this audit |
| **TODO** | reaches our port, changes output or could, not yet ported |
| **TODO (owner)** | as TODO, in a module this batch does not own; named owner must take it |
| **INERT** | the upstream change cannot change our output (comments, asserts, logging, formatting, GUI-only) |
| **N/A** | upstream file is out of scope per `docs/PORT_PLAN.md` (GUI, SLA, arrange, preset/app config, 3MF writer, Draco, libvgcode) |
| **UNCHECKED** | listed because it changed; nobody has read the hunks yet |

## What has and has not been checked

Checked hunk by hunk, with both revisions open:

* `PrintConfig.cpp`, `PrintConfig.hpp`, `PrintConfigConstants.hpp`
* `Config.cpp`, `Config.hpp`
* `PrintApply.cpp`
* `Preset.cpp` — only its `print_options()` / `filament_options()` / `printer_options()`
  key lists, which is all the headless path reaches
* `Feature/FuzzySkin/FuzzySkin.{cpp,hpp}` — read in full, to settle what `fuzzy_skin`'s
  new default means
* `CommonDefs.hpp`

Triaged from `git log --oneline 05533a7fd3..v2.3.2 -- <file>` plus a targeted read of the
hunks the commit subjects pointed at, **not** read line by line:

* everything in the Tier 1 and Tier 2 tables below

Not examined at all beyond the commit subjects: everything marked UNCHECKED, and the
`N/A` block at the end. Do not treat an `INERT` in Tier 3 as a line-by-line verdict; it
means the commit subjects and the numstat together give no plausible route to our output.

## Line-number citations in Rust doc comments

The pin bump rewrote `OrcaSlicer 05533a7fd3` to `OrcaSlicer v2.3.2` in 170 module doc
comments. It did **not** revalidate the `file.cpp:NNN` citations in those comments, and
many are now wrong by hundreds of lines: `GCode.cpp` alone moved its
`append_full_config` call site by roughly 300 lines, and `GCodeProcessor.cpp` was
rewritten around the arc work.

Revalidated by hand in this batch (the files this batch edits):
`print_config/{defs,enums,legacy,statics,dynamic,mod}.rs`, `config.rs`, `print/apply.rs`.

Everywhere else the citations are stale-until-touched. The rule going forward: when you
edit a line that carries a citation, re-resolve it against the new pin in the same change.
A sweep is not worth a separate pass — a citation nobody is reading is not costing
anything, and a bulk `sed` over line numbers cannot be verified.

---

## What the bump measured

Baseline before the bump, from `tests/acceptance/output/acceptance-rust.json`:
56/56 pass, filament median -0.0414%, print-time median **-1.5103%**.

After the bump and the two waves it unblocked: 56/56 pass, filament median
-0.0414%, print-time median **-0.0493%**, and cases within ±1% on time went
10/56 -> 55/56. **That -1.46 points of print time is the estimator
workstream's**, not the config layer's: it is v2.3.2's arc discretisation
(item 1), which could not be ported while the pin was behind the oracle. The
bump is what made it a port rather than a divergence.

The config layer's own contribution, isolated by reverting *only* the
`fuzzy_skin` default and rebuilding (same binary otherwise):

* 20 of 56 cases move, every one of them by less than 0.003% of its filament
  value. 56/56 pass in both. Medians unchanged; mean |filament delta| against
  the oracle 0.07142% -> 0.07138%.
* The mechanism is not fuzzy skin. `group_region_by_fuzzify` sets
  `has_fuzzy_skin` whenever the region's type is anything but `None`
  (FuzzySkin.cpp:199, unchanged in v2.3.2), and `disabled_fuzzy` is "anything
  but `None`". `has_fuzzy_skin` is then what makes
  `PerimeterGenerator`'s `surface_simplify_resolution` 5x finer when arc
  fitting is on, so the new default coarsens the slice simplification. The
  cases that move are exactly the curved ones — M4 cylinder, M5, M10 dome,
  M11, M12; the 20 mm cubes do not move at all, having no curvature to lose.
* Direction: the four M4 cases go +0.0034% -> +0.0018% against the oracle,
  M8-P1 +0.0006% -> +0.0000%, M10-P1 +0.0002% -> -0.0005%, M7-P1 +0.0099% ->
  +0.0128%. Marginally better on average, and *correct either way*: the
  oracle's own footer on every corpus case reads
  `fuzzy_skin = disabled_fuzzy`, so this is the value 2.3.2 sliced with.

Everything else in the config layer measured as no change at all:
`bed_temperature_formula` cannot differ on a single-filament print by
construction and the two-filament wipe-tower oracles still match; the range
changes are validation-only; the enum renumbering is not ordered anywhere; and
the flush-matrix wiring (below) moves zero cases.

### Also landed in this batch, from the exporter workstream's queue

`pipeline.rs`'s `build_config_multi` now computes `flush_volumes_matrix` from
the filament colours (`flush_vol_calc::calc_flush_volumes_matrix`,
OrcaSlicer.cpp:3246-3405) instead of requiring it as an override. Two fixes to
the handed-over patch: it has to run *after* the override loop, because the
selected colours arrive as `--set filament_colour=...` and upstream reads them
from a different config object (`m_extra_config`) than the project's; and it is
guarded on `filaments.len() > 1`, because `build_config_multi` is used whenever
there are any overrides, which is every corpus case. 0 of 56 cases move.

One deviation is left in and documented at the call site: upstream recomputes
whenever colours were *selected*, even over a matrix the project already had,
whereas here an explicit `--set flush_volumes_matrix=...` suppresses the
computation. `print::wipe_tower_tests`'s three cases pass both, and upstream's
guard would discard the matrices they pass. Those overrides are the workaround
for this computation being unwired; when the exporter workstream removes them,
this guard should become upstream's exactly.

## Two findings that are not pin drift, found while chasing it

**`full_print_config()` is seeded from the static class, not from the preset
option lists.** *(Closed. See the end of this section.)* `footer_parity.py`'s eleven `gui preset defaults` rows, plus
`printer_agent`, plus `filament_colour_type` and `filament_multi_colour`, all
have one cause: upstream's footer comes from the `DynamicPrintConfig` that
`PresetBundle` assembled out of `Preset::print_options()` /
`filament_options()` / `printer_options()`, while ours comes from
`FullPrintConfig::defaults()`, i.e. from `PRINT_CONFIG_CLASS_DEFINE`. Keys that
are in `PrintConfigDef` and in a preset option list but in no static class —
`printer_agent` is the clean example, and it is defined in `defs.rs` — can
therefore never appear in our footer. `filament_colour_type` and
`filament_multi_colour` are the same shape and existed at the *old* pin too,
which is how they were briefly failing `--check` as unclassified while looking
like drift. Fixing the class means seeding the full config from the option
lists; it is a `pipeline.rs` change, not a `defs.rs` one, and it is the only
remaining structural item in the config layer.

*Closed.* `print_config/preset_options.rs` ports the five option-name arrays and
`DynamicPrintConfig::full_fff_config` applies them at their definition defaults,
which the pipeline now seeds from. All twelve `gui preset defaults` rows and
`printer_agent` are gone, no new difference appeared, and 0 of the 56 cases
moved a digit. Two things had to come with it: `apply_only`'s step order
(Config.cpp:461-499 creates the key from the def before reading the source --
the port had it inverted, which is what made the lists unusable as a seed), and
"set all the nullable values to nils" (PresetBundle.cpp:262-272), without which
five of the sixteen `filament_*` extruder overrides reach the footer because
their *definition* default is the extruder option's values rather than a nil.
`footer_parity.py --check` is down to four rows: three fixture-side preset names
and one harness-side plate index.

A thing worth knowing that this work turned up: **OrcaSlicer has two config
assemblies and they do not agree on the key set.** The GUI hands `Print::apply`
`PresetBundle::full_config()`, i.e. the union above. The CLI never builds a
`PresetBundle` -- `m_print_config` starts empty, takes whatever the
`--load-settings` JSONs carry, and is then squared with a static
`FullPrintConfig` (OrcaSlicer.cpp:3524-3537), so its key set is *profile keys u
FullPrintConfig members*. The 56 ground-truth files were sliced in the GUI from
imported `.orca_printer` bundles, which is why their footers carry
`host_type = octoprint` and `pellet_flow_coefficient = 0.4157` that no fixture
profile mentions. Matching the corpus means following the GUI's assembly.

**`ConfigOptionDef::min`/`max` being `int` was hiding nine bounds.** Noted under
item 10, but worth separating: this was not a v2.3.2 behaviour change we had to
follow so much as a bug we had faithfully reproduced. `fuzzy_skin_point_distance`
carried upstream's comment "point distance cannot be 0! Otherwise we get
infinite loop + OOM due to infinite line division" against a bound that
truncated to `0`.

## Tier 1 — changes geometry, flow, speeds or G-code text, and reaches us

### 1. `GCode/GCodeProcessor.{cpp,hpp}` — 1605 + 148 lines — TODO (gcode_processor owner)

The single largest behavioural delta, and the one with a measured signature. Four
separate changes to the time estimator:

* `1394a3ccf` / `72711231f` **imported PrusaSlicer's G2/G3 arc discretisation**: every
  arc is split into `G1` segments *before* timing, so an arc is no longer timed as a
  straight chord. This is most of the corpus's -1.4% print-time bias.
* `90cd00382` + `74f75bb90` **added junction-deviation support to time estimation**, then
  upgraded it. At the old pin the estimator had no JD path at all. Our
  `gcode/gcode_processor/config.rs` already names `junction_deviation`, which suggests
  part of this was ported ahead of the pin; that needs confirming against v2.3.2 rather
  than against the old pin.
* `84b5906ff` + `04bf8b6bb` **fixed `extruder_id` indexing into the machine limits**, so
  the estimator was reading the wrong `machine_max_*` entries. This moves times on every
  multi-extruder case and on any printer whose limits vectors are not uniform.
* `bdbeb3415` **accumulates total estimated time in `double` instead of `float`**.

Also `318b7742c` (pressure-advance view) and `4af168bac` / `6e9fbc90e` (preview
interpolation) — GUI preview only, INERT for us.

Supporting files for the arc work, same owner: `Geometry/ArcWelder.{cpp,hpp}` (+32/+71)
and `GCodeReader.{cpp,hpp}` (+45/+5), both TODO.

**Do not chase the -1.5% time median from any other module until this lands.**

### 2. `GCodeWriter.{cpp,hpp}` — 196 + 9 lines — **PORTED**

**Now also the home of `enable_power_loss_recovery`**, whose config half landed
in this batch: the enum exists, parses and migrates from the old bool, and
nothing emits the command.

This file resolves a standing mystery. `docs/REACHABILITY.md` recorded that on
`M10-P13` (`enable_arc_fitting = 0`) the oracle emits a 13-segment `G1` helix for the
spiral layer-change lift where this port emits 59 `G3`s, and concluded it must be an
"oracle-build difference" because *no code at the old pin linearises that lift*. It is
not a build difference:

* `f9d551929` **"Scale emulated spiral Z-hop segments based on slicing resolution"** —
  the linearisation, and the segment count, come from here.
* `f48a438b2` "Fix Spiral Z-Hop arc handling", `855870e25` "Fix emulated spiral Z-hop XY
  offset on multi-plate slicing" — same subsystem.
* `cc585a646` "Bring back 'Only lift Z below' can be disabled" — changes *whether* a lift
  happens, by config.
* `7c91459c3` + `5c547ea4a` emit power-loss-recovery G-code, gated on the new
  `enable_power_loss_recovery` enum. New G-code lines.
* `21399999f` "add eager lift function".
* Rename only: `LiftType::LazyLift` -> `LiftType::SlopeLift` (same discriminant, 2). Our
  `gcode/gcode_writer.rs:24`, `gcode/export.rs:833,853,892`,
  `print_object/overhangs_for_lift.rs` and `gcode/export/tests.rs:1028` still say
  `LazyLift`. Cosmetic, but it should follow the pin.

**Status: done.** `f9d551929`'s linearisation, `eager_lift` and
`enable_power_loss_recovery` are all in, and the `M10-P13` helix is byte-identical to the
ground truth. `GCode::retract` carries the new `apply_instantly` argument and passes it
`true` at the nine injection call sites v2.3.2 changed. The
`docs/REACHABILITY.md` bullet is rewritten and `docs/OPTIONS.md`'s
`enable_power_loss_recovery` row has moved to "Wired since the audit".

Two renames were deliberately *not* taken: `lift` -> `lazy_lift`, because
`print/apply.rs`'s tests call `lift` and that file is another owner's, and
`LiftType::LazyLift` -> `SlopeLift`, left alone for the same reason now that the `lift`
name stays. Both are cosmetic; neither moves a byte.

Also closed on the way, because item 1's `eager_lift` exposed it: `insert_timelapse_gcode`
is still a stub that emits nothing, but it now reproduces the one side effect that is
visible in the file -- upstream forgets the writer's position whenever the rendered
template is non-empty, and a writer with an unknown position splits its next
`travel_to_xyz` into XY then Z, which is what the oracle does at the top of every layer.
Without that the eager lift's descent was being swallowed by a combined diagonal, worth
0.49% of print time across the BBL corpus.

### 3. `GCode.cpp` / `GCode.hpp` — 702 + 16 lines — **PARTLY PORTED** (export owner)

* `d58d9be07` **`wipe_tower_type` printer setting replaces vendor-based wipe-tower
  selection.** At the old pin the choice between the BBL `WipeTower` and the Prusa
  `WipeTower2` generator was made from the printer vendor; in v2.3.2 it is the new
  `wipe_tower_type` enum (default `type2`). Our `print/wipe_tower.rs` and
  `gcode/export/wipe_tower_integration.rs` select on vendor. **This can switch the entire
  tower generator for a given profile** — the largest single-config output risk in the
  bump after the time estimator. The config half (the key, the enum, the default) lands in
  this batch; the selection logic is the export/wipe owner's.
* `769fc137c` + `cd5c8f2ad` **wipe-tower interface features** (preheat / cooldown), gated
  on the five new `filament_tower_interface_*` keys plus
  `enable_tower_interface_features` and `enable_tower_interface_cooldown_during_tower`.
  New tower geometry and new temperature commands when enabled. Default off, so corpus
  risk is nil until a profile turns it on.
* `c085eb845` "machine envelope G-code emitting wrong limits due to broken `extruder_id`
  indexing" — **changes the `M201`/`M203`/`M204`/`M205` text we emit.** Same root cause as
  the estimator fix in item 1. Cheap, checkable, and it moves G-code bytes.
* `f08cae6c5` "Adjust resonance avoidance speed calculation" — **speeds.** Wave 13 ported
  the resonance clamp against the *old* pin; it needs re-reading.
* `384251106` "round `flush_volumes_matrix` values to integers" — **purge volumes, i.e.
  filament totals on multi-material prints.**
* `2f2f0df6a` adds `file_start_gcode` emission and the `print_time_sec` /
  `filament_length_m` placeholders — new G-code text at the top of the file.
* `7c91459c3` "Emit Disable Power Loss Recovery".
* `b89f67e43` "Fix Intra-layer 'As Object List' not working", `3a61fefa3` wipe tower
  "infinite out of bed line" fix, `eb6da907a` multi-material wipe-tower crash.

**Status.** Done by the export workstream:

* `d58d9be07` **`wipe_tower_type`** — `Print::wipe_tower_type()` plus the six selection
  sites (`print/wipe_tower.rs`, `gcode/tool_ordering.rs`, `gcode/export.rs`,
  `gcode/export/wipe_tower_integration.rs`). The option left the audit baseline. Corpus
  unmoved, as it must be: every fixture profile leaves the option at `type2` and the P1S
  is a BBL machine.
* `c085eb845` **machine envelope** — `print_machine_envelope` was not ported *at all*, so
  all 56 cases were missing their four `M201`/`M203`/`M204`/`M205` lines, not just the
  Creality ones (both fixture printers are `gcode_flavor = marlin`). Now byte-identical to
  the ground truth on both. `emit_machine_limits_to_gcode` left the baseline too.
* `21399999f` **`eager_lift`** plus `GCode::retract`'s new `apply_instantly` argument at
  the nine injection call sites v2.3.2 changed. This is what made `M10-P14`'s layer-change
  `G3 Z.8 I1.217 J0 P1  F30000` match, and `M10-P13`'s 13-segment helix with it.
* `7c91459c3` / `5c547ea4a` **power-loss recovery** emitted at the first-to-second-layer
  transition and at the end of the file.
* The v2.3.2 narrowing of the **timelapse stops**: `is_BBL_Printer() ||
  !time_lapse_gcode.empty()` on `need_insert_timelapse_gcode_for_traditional`
  (GCode.cpp:4433) and `is_BBL_Printer()` on the layer-start one (4961). This was the
  single biggest accuracy item in the file: the Creality cases were taking a mid-layer
  retract-wipe-lift per layer that v2.3.2 does not, which is why
  `retraction_minimum_travel` looked broken when it was not. Their retraction counts now
  equal the oracle's and the P4 exporter time median went +0.207% -> +0.016%.

Still open in item 3: `769fc137c` / `cd5c8f2ad` (wipe-tower interface features, default
off), `f08cae6c5` (resonance-avoidance speed, needs re-reading against v2.3.2),
`384251106` (`flush_volumes_matrix` rounding), `2f2f0df6a` (`file_start_gcode` — see
below), `b89f67e43`, `3a61fefa3`, `eb6da907a`.

`file_start_gcode` **cannot be closed by the export owner alone.** The emitter is eight
lines at the very top of `_do_export`, but it hands the placeholder parser
`print_time_sec` and `used_filament_length` bound to two *new* `GCodeProcessor::ETags`
entries (`@PRINT_TIME_SEC@`, `@USED_FILAMENT_LENGTH@`), and `GCodeProcessor::finalize`
substitutes them (GCodeProcessor.cpp:1112-1113). Our `RESERVED_TAGS` /
`RESERVED_TAGS_COMPATIBLE` are 18 entries where v2.3.2 has 20, and
`gcode/gcode_processor/**` is the processor owner's. Emitting the template without the
substitution would ship the placeholder text into the file. The processor half has to
land first.

### 4. `Brim.cpp` — 1145 lines (mostly deletions) — **PORTED**

`3dc80593b` "Brim: optionally generate brim from Elephant Foot Compensation outline".
The brim generator was substantially rewritten and the new `brim_use_efc_outline` object
key (default `false`) selects the new outline source.

**Read, and the worry does not survive the reading.** The diff is 992 deletions and 153
insertions. The deletions are the PrusaSlicer-derived brim Orca no longer calls
(`max_brim_width`, `get_print_bottom_layers_expolygons`,
`get_top_level_objects_with_brim`, `top_level_outer_brim_islands`,
`top_level_outer_brim_area` x2, `inner_brim_area` x2, `make_inner_island_brim` x2,
`make_inner_brim` x2), three includes, two dead locals in `make_brim` and a log line; a
further large block shows as changed only because one `for` body was re-indented. The
default path is byte-identical, because with the gate off every one of the four new call
sites selects `object->layers().front()->lslices`, which is what the code used
unconditionally before.

Ported: the gate `use_brim_efc_outline` (`brim_use_efc_outline &&
elefant_foot_compensation > 0 && elefant_foot_compensation_layers > 0 && raft_layers ==
0`) and the one call site that reaches this port, `outer_inner_brim_area`'s base slices,
per-volume-group slices and `objectIsland`. Not ported, each for a reason already in
`brim.rs`'s module doc: `make_brim_ears`'s ear snapping (painted ears, `btPainted`, need
the seed points) and with it the three new geometry helpers that exist only to serve it,
and `make_brim`'s bounding-box loop. The two now-dead helpers were deleted here too.

### 5. `Fill/*` — 544 lines across 13 files — TODO (fill owner)

* `f27605eac` "3d honeycomb bug fix (with infill combination) **improve bridge
  direction**" — this is the commit that comments out `determine_bridging_angle`'s fixed
  CrossHatch / 3D-honeycomb angle branch. It is **already a measured corpus
  discrepancy**: `docs/LEDGER.md`'s Fill row records that `M1-P18`'s internal bridge at
  z = 19.2 is laid at 90 degrees where the oracle lays 7.1, and that disabling the branch
  reproduces the oracle exactly (752.30 mm, net E identical). It was left active "pending
  a decision". **The decision is made: the pin is v2.3.2, so the branch must go.** This
  is the cheapest confirmed accuracy win in the bump. Touches `Fill3DHoneycomb.cpp` and
  `PrintObject.cpp`.
* `506fde8f8` "Clipper 2 multiline Infill" — reaches `FillRectilinear`, `FillBase`,
  `FillConcentric`, `FillHoneycomb`, `FillPlanePath` and brings two new upstream files,
  `Clipper2Utils.{cpp,hpp}` (+216/+21) and `Clipper2ZUtils.hpp` (+167), which **we do not
  have at all** (no Clipper2 in `crates/`). Our fill modules already carry a `multiline`
  concept, so some of this was ported from somewhere; which revision it was ported
  against needs establishing.
* `ce1d91024` "Fix missing infill layers (`fill_surface_by_multilines` &
  `fill_surface_trapezoidal` bug fix)" — **missing layers of infill is a filament-total
  change.**
* `4046e39ff` density handling for adaptive-cubic / support-cubic / lightning multiline.
* `2a0cfdb35` "Fill Adaptive disconnecting from walls at low density. **Disable rotation
  as infill type does not support it**" — interacts directly with the rotation-template
  metalanguage that wave 13 ported.
* `c30235546` "Isolate narrow regions in internal solid surfaces for non-line infill
  patterns", `4c90144b9` "Fix zigzag symmetry", `1528c2cf3` "Skip top surfaces with
  non-positive density", `2877c6032` "Improve connect infill for multiline".
* `c6e4ac1c4` fixed ironing angle and `c0c1ddfda` filament ironing override — the
  behaviour behind the new `ironing_angle_fixed` and `filament_ironing_*` keys; reaches
  `Fill.cpp` and `FillBase.{cpp,hpp}`.
* `72a2eaf82` "Small memory optimization for some infills" — touches five fill patterns;
  needs confirming it is allocation-only and not an iteration-order change.

### 6. `Support/*` — 5 files, +15/-101 — **PORTED**

Audited hunk by hunk. The real diff is smaller than the 115-line estimate this document
carried: `git diff 05533a7fd3 v2.3.2 -- src/libslic3r/Support` is 5 files, +15/-101, and
80 of the 92 deleted lines of `SupportCommon.cpp` are one deleted function.

| hunk | upstream | status |
|---|---|---|
| `remove_bridges_from_contacts` **deleted** | `SupportCommon.{hpp,cpp}` | see below |
| unused `max_bridge_length` local removed | `SupportMaterial.cpp:1393` | **INERT** — a dead local |
| `if (move_step < EPSILON) return;` | `TreeModelVolumes.cpp:668` | **PORTED** |
| `smipRectilinearInterlaced` ahead of the `smsGrid` test | `SupportCommon.cpp:1578` | **PORTED** |
| hollow organic branch gated on `support_base_pattern` | `SupportCommon.cpp:1748` | **PORTED** |
| `generate_overhangs` moved **inside** `#if 0` | `TreeSupport3D.cpp:188 -> :330` | see below |
| comment removed above `generate_support_toolpaths` | `TreeSupport3D.cpp:3552` | **INERT** |
| `SupportMaterialStyle` renumbered | — | **PORTED** (item 9) |
| `469266163` "Raft, support interface fix and overhaul" | reverted by `dfbdcad76` | **do not port** |

* **`398c72dd6`, "fix crash when xy_dist = 0 for organic tree."** `xy_min_distance` is
  `min(support_xy_distance, support_xy_distance_overhang)`, so a zero
  `support_object_xy_distance` takes it to 0; a radius-0 avoidance task then has
  `move_step == 0` and `round_up_divide` divides by it. Three sibling call sites had to be
  corrected with it: upstream writes plain `offset` at `TreeModelVolumes.cpp:518`, `:521`
  and `:548`, and this port had `expand_jt`, which adds a `delta > 0` debug assertion
  upstream does not have. That assertion fired before the division ever did, on exactly
  this configuration. Identical geometry either way — `expand_jt` is `offset_jt` plus the
  assertion. Pinned by
  `support::tests::an_organic_tree_with_zero_xy_distance_does_not_divide_by_zero`.
* **`5093a3dab`, interlaced interfaces.** `smipRectilinearInterlaced` now takes the
  alternating `raft_interface_angle` **before** the `smsGrid` test, so grid + interlaced
  alternates where it used to be pinned to the fixed `interface_angle`. That pair is the
  only combination the hunk changes; all 56 corpus cases carry
  `support_interface_pattern = auto`, so none of them moves. Extracted as
  `support_common::support_interface_angle` because it is not separable from the rest of
  `generate_support_toolpaths` any other way, and pinned over the whole 2x3 matrix by
  `support::tests::an_interlaced_interface_alternates_its_angle_even_under_the_grid_style`.
* **`0c666da43` / `5e30783dc`, base patterns for organic supports.** The hollow
  single-sheath branch is now a special case for `support_base_pattern` of hollow or
  default; any other pattern falls through to the ordinary filler and becomes real base
  infill. Measured on `M2_overhang_shelves` with the Ender 3 S1 fixtures: 7879.2 mm of
  support extrusion hollow, 12058.0 mm rectilinear. Before the hunk the two were
  identical. The 5 corpus cases that enable support are all `support_style = grid`, so
  none of them moves either.
* **`remove_bridges_from_contacts` is deleted at v2.3.2**, and its only remaining caller —
  the `config.bridge_no_support` block inside `TreeSupport3D.cpp`'s `generate_overhangs` —
  is commented out in the same change. This port still has both
  (`support_common::remove_bridges_from_contacts`, called from
  `tree_support_3d::generate_overhangs`), deliberately: `generate_overhangs` is **dead
  upstream at this pin**, which is the next bullet, and the port keeps it as the overhang
  detector the tree tests drive in isolation. Nothing in production reaches it.
  `SupportMaterialInternal::remove_bridges_from_contacts` — the BBS overload in
  `SupportMaterial.cpp`, which the classic generator does call — is a different function
  and is untouched by the delta.
* **`generate_overhangs` is now inside `#if 0` at v2.3.2.** The `#endif` at
  `TreeSupport3D.cpp:188` moved to `:330`, which swallows `getPolygonAsString` and
  `generate_overhangs` whole. It was already unreachable before the move (its only caller
  is the `#else` arm of a `#if 1`), so this is a dead-code tidy-up, not a behaviour
  change. This port keeps it live as the `None` fallback of `generate_support_areas`;
  production always passes `Some(..)` from
  `tree_support::detect_overhangs_for_organic`, which is the live `#if 1` arm. Recorded
  rather than deleted because the tests drive it.

Measured: the 56 corpus G-code files are **byte-identical** before and after this batch
(compared in a private worktree at `7fbe249` with only this batch's paths applied), and the
corpus stays 56/56.

### 7. `GCode/PressureEqualizer.{cpp,hpp}` — 161 + 1 lines — **PORTED**

* `8f5a5a9b1` "Fix extrusion rate smoothing **unnecessarily slowing down the entire
  line**" — a direct change to emitted feedrates wherever `smooth_coefficient` is set.
* `d390524db` "pressure equalizer moves past the original end of the line when processing
  very short movements".

Both are speed-text changes, and **the corpus does not exercise the equalizer at all**:
all 56 ground-truth files carry `max_volumetric_extrusion_rate_slope = 0`, so it is never
constructed. `tests/reachability`'s `pressure_equalizer` row runs its own overlay and is
the only coverage.

Both are ported. `8f5a5a9b1`'s accel-then-decel path has a test (an interior peak in the
emitted feedrate profile, which the single-slope path cannot produce), mutation-checked.
`d390524db`'s `t_acc` has none, and that is recorded honestly in the commit: the only
reader compares `t_acc` against `t_total`, the two are in mismatched units upstream
(seconds from a mm^3/s^2 slope against minutes from a mm/min feedrate), and on every
input tried -- a slope sweep from 1.8 to 60000, rate steps from trivial to 5x -- the
comparison went the same way under both formulas and the line went out at one slope
either way.

### 8. Small, high-leverage G-code-text changes — TODO

| Upstream | Lines | Commit | Effect |
|---|---:|---|---|
| `GCode/SmallAreaInfillFlowCompensator.{cpp,hpp}` | 25 + 8 | `81dd15379` | **flow** on short extrusions; our port has the module and `gcode/export.rs` still has three unported fixed-speed call sites |
| `GCode/CoolingBuffer.cpp` | 4 | `29addf5ca` | fan speed not reset after ironing — `M106` text |
| `GCode/SeamPlacer.cpp` | 12 | `ecc2c91e3` | aligned back seam on **mirrored** objects — seam position is geometry |
| `GCode/ToolOrdering.{cpp,hpp}` | 71 + 3 | `478e8bda1`, `ed3f0e289`, `d58d9be07` | non-BBL filament grouping now maps all tools to group 0; wipe-tower-type plumbing. **Tool order changes the whole file.** (tool_ordering owner) |
| `GCode/WipeTower.{cpp,hpp}` | 129 + 17 | `cd5c8f2ad`, `b9cd05dc8` | tower interface features; negative `prime_tower_extra_rib_length` crash (wipe owner) |
| `GCode/WipeTower2.{cpp,hpp}` | 156 + 39 | `545cdc74c`, `f054e3ad9`, `ef876fe57`, `0f397492e`, `96be9f94e` | **first layer leaves gaps at spacing != 100%**; skirt bbox from the actual first-layer polygon; auto-brim; SEMM Y offset. Our `WipeTower2` is pinned tower-line-for-tower-line against a 2.3.2 oracle, so these are probably already reflected in the fixture — confirm, don't assume (wipe owner) |
| `FlushVolCalc.cpp` | 3 | `eab86797d` | relaxed flushing-volume thresholds — **purge volume, i.e. filament** |
| `Slicing.cpp` | 6 | `b9ada2542` | adaptive layer-height profile used the *compensated* Z; now uncompensated. **Layer heights.** |
| `PlaceholderParser.cpp` | 13 | `0aac0478e` | placeholder-parser bug fixes — custom-G-code text |
| `Algorithm/LineSplit.cpp` | 5 | `a5b8f4608` | fuzzy-skin crash fix |
| `Feature/FuzzySkin/FuzzySkin.{cpp,hpp}` | 93 + 2 | `01a2193ad`, `a5a5cad09`, `b37f68d77`, `c9ffc5a69` | open vs closed path handling, loop re-closing, painted-fuzzy artifacts; plus the `disabled_fuzzy` enum. **Geometry when fuzzy skin is on.** Our fuzzy skin is already a declared deliberate divergence (deterministic seeding) so there is no byte oracle for it |
| `Polygon.cpp` | 57 | `52c2a85d2` | UNCHECKED — "Fix tests"; could be anything |
| `Line.{cpp,hpp}` | 15 + 2 | `692323049` | UNCHECKED — path conflict check |

---

## Tier 2 — the config layer (this batch)

### 9. `PrintConfig.{cpp,hpp}` + `PrintConfigConstants.hpp` — 1108 + 60 + 7 — PORTED in this batch

Full detail in the commit that lands it. Summary:

**20 new keys**, all of them added to the `Preset` option lists upstream, which is why 14
of them show up as `missing` rows in `tools/footer_parity.py`:

| Key | Type | Default | Scope |
|---|---|---|---|
| `brim_use_efc_outline` | bool | `false` | object |
| `enable_power_loss_recovery` | enum `PowerLossRecoveryMode` | `printer_configuration` | printer |
| `enable_tower_interface_features` | bool | `false` | full print |
| `enable_tower_interface_cooldown_during_tower` | bool | `false` | full print |
| `filament_ironing_flow` | percents, nullable | nil | region |
| `filament_ironing_spacing` | floats, nullable | nil | region |
| `filament_ironing_inset` | floats, nullable | nil | region |
| `filament_ironing_speed` | floats, nullable | nil | region |
| `filament_tower_interface_pre_extrusion_dist` | floats | `10.` | printer |
| `filament_tower_interface_pre_extrusion_length` | floats | `0.` | printer |
| `filament_tower_ironing_area` | floats | `4.` | printer |
| `filament_tower_interface_purge_volume` | floats | `20.` | printer |
| `filament_tower_interface_print_temp` | ints | `-1` | printer |
| `file_start_gcode` | string | `""` | printer |
| `ironing_angle_fixed` | bool | `false` | region |
| `printer_agent` | string | `""` | printer, `nocli` |
| `support_object_skip_flush` | bool | `false` | printer |
| `wipe_tower_type` | enum `WipeTowerType` | `type2` | printer |
| `print_time_sec` | string | — | CLI/statistics def only |
| `used_filament_length` | string | — | CLI/statistics def only |

**Three defaults changed, all output-relevant:**

* `bed_temperature_formula`: `btfFirstFilament` -> `btfHighestTemp` (`479fbc85c`). Decides
  which filament's bed temperature reaches `M140`/`M190`. Single-filament prints are
  unaffected by construction; multi-filament prints can change bed temperature.
* `fuzzy_skin`: `None` -> `Disabled_fuzzy` (`b37f68d77`, `72db7fa4d`). The semantics of
  `none` changed with it: `none` is now labelled "Painted only" and `disabled_fuzzy` is
  the real off switch. `should_fuzzify()` returns false for both, so the *unpainted* path
  is identical; the difference is in `PrintApply.cpp`, where a fuzzy-skin-painted region
  is promoted to `FuzzySkinType::All` **unless** the value is `Disabled_fuzzy`. So the
  default flip only changes output for models carrying fuzzy-skin paint.
* `wipe_tower_type`: new, default `type2` — see item 3.

Plus three defaults rerouted through `PrintConfigConstants.hpp` macros with **identical
values** (`INITIAL_LAYER_HEIGHT 0.2`, `INITIAL_RAFT_LAYERS 0`,
`INITIAL_REDUCE_CROSSING_WALL false`) and a batch of `0` -> `0.f` literal changes that are
no-ops.

**Range changes**, which only became meaningful because of item 10:

* `fuzzy_skin_point_distance`: `min 0 -> 0.01` with the upstream comment "point distance
  cannot be 0! Otherwise we get infinite loop + OOM due to infinite line division".
* `default_junction_deviation` / `machine_max_junction_deviation`: max `1 -> 0.5`, min
  `0 -> 0.f`.
* `infill_shift_step`-family "Maximum number of lines for infill pattern": max `5 -> 10`.
* one `max 100 -> 120`, one new `max 300`.

**Enum changes:**

* `FuzzySkinType` gains `Disabled_fuzzy = 4`, key `"disabled_fuzzy"`.
* **`SupportMaterialStyle` is renumbered**: `smsTreeOrganic` moves from 6 to 3 and
  `smsTreeSlim`/`smsTreeStrong`/`smsTreeHybrid` shift up to 4/5/6 (`5c9f6a82f`). The
  string keys are unchanged, so profile text round-trips either way, and every upstream
  comparison is against a named enumerator (`is_tree()` takes `SupportType`, not
  `SupportMaterialStyle`), so this is **semantically inert upstream**. It is still ported,
  because the discriminant is what `ConfigOption::Enum` stores and what any future
  integer comparison would read.
* `BedType`'s key spelling: `"Supertack Plate"` -> `"SuperTack Plate"`, in both
  `s_keys_map_BedType` and `curr_bed_type`'s `enum_values`. **This is profile and footer
  text**: a profile written by 2.3.2 saying `SuperTack Plate` would not have parsed at the
  old pin.
* New `PowerLossRecoveryMode { PrinterConfiguration, Enable, Disable }` and
  `WipeTowerType { Type1, Type2 }`.
* `NozzleType` gains `ntE3D` before `ntCount` (`104cbb7b9`), shifting `ntCount` from 5 to
  6. `nozzle_type`'s `enum_values` list does *not* expose it, so no profile text changes.
* `LiftType::LazyLift` -> `SlopeLift` — rename only, see item 2.

**Legacy handling (`PrintConfigDef::handle_legacy`):**

* `enable_power_loss_recovery` migrates bool to enum: `"1"`/`"true"` -> `"enable"`,
  `"0"`/`"false"` -> `"disable"`.
* `machine_switch_extruder_time` -> `machine_tool_change_time` rename.

**Not ported, with reasons:**

* `extend_extruder_variant()` and `normalize_stride2_floats()` plus the rework of the
  `set_with_restore` path in `DynamicPrintConfig` (`4f8097f7f`, "Fix three regressions in
  the multi-tool extruder tab system"). These normalise per-extruder-variant vectors when
  a *multi-variant* preset is loaded through the preset/tab machinery. The headless
  path builds its config from JSON profiles and never walks the variant-restore code, and
  `skip_error`'s new `resize`-instead-of-throw behaviour only changes which exception a
  malformed multi-variant preset raises. Recorded here so the next reader does not think
  it was missed.
* `DynamicConfig::diff_report()` and its `operator<<` — a human-readable diff dump for
  logs and the GUI. Nothing in the slicing path calls it.
* The `STATIC_PRINT_CONFIG` macro's `static volatile int ret = 1; return ret;` — an MSVC
  initialisation-order workaround with no Rust equivalent.
* `coPointsGroups` / `ConfigOptionEnumsGenericNullable` in the cereal archive switches —
  serialisation to the binary archive, which this port does not implement.

### 10. `Config.{hpp,cpp}` — 365 + 93 — PORTED in this batch

Two real semantic changes hiding in a large reformat:

* **`ConfigOptionDef::min` / `max` changed type from `int` (`INT_MIN`/`INT_MAX`) to
  `float` (`-FLT_MAX`/`FLT_MAX`)** (`69861b57f`, reverted by `263b59288`, redone properly
  in `dc27345b0`). At the old pin, `def->min = 0.01` **truncated to 0**: every fractional
  bound in `PrintConfig.cpp` was silently a no-op, which is why
  `fuzzy_skin_point_distance`'s new `min = 0.01` reads as a "range change" above when it
  is really the bound finally taking effect. Our `config.rs` had `min: i32` / `max: i32`,
  faithful to the old pin, and `defs.rs` therefore passed integers.
* **`is_value_valid(double, max_precision = 4)`** replaces the four raw
  `v < min || v > max` comparisons in `validate(FullPrintConfig)`. It is not just a
  predicate: it treats `NaN` as valid for nullable options, rejects negatives when
  `min == 0`, and accepts a value within `1e-4` of either bound. Range-validation
  behaviour therefore changes for every float and int option.
* **Float comparison: `operator==` on `ConfigOptionFloat`, `ConfigOptionFloats`,
  `ConfigOptionPercent(s)`, `ConfigOptionFloatOrPercent` and the free
  `FloatOrPercent` operators now use `is_approx` instead of exact `==`** (`f91971baf`).
  `operator<` keeps exact `<` on the value and only uses `is_approx` for the
  percent-flag tiebreak. This is what `Print::apply`'s diff and `PrintBase`'s step
  invalidation compare with, so it decides which steps are invalidated when a config
  changes. A one-shot CLI slice invalidates everything once and never re-diffs, so the
  corpus cannot see it; it is ported because a wrong `==` is exactly the kind of thing
  that looks fine until the first incremental re-slice.
* `ConfigBase::opt<TYPE>()` now logs a warning and returns `nullptr` on a type mismatch
  instead of silently returning `nullptr` — INERT (logging).

### 11. `PrintApply.cpp` — 8 lines — PORTED in this batch

`b37f68d77`: the three sites that promote a fuzzy-skin-painted region to
`FuzzySkinType::All` now skip the promotion when the region's value is
`Disabled_fuzzy`. `a5f00c413` is a `const Polygon` -> `const Polygon&` loop-variable fix
(INERT).

### 12. `Preset.cpp` / `Preset.hpp` / `PresetBundle.{cpp,hpp}` — 116 + 44 + 247 + 6 — N/A except the option lists

`docs/PORT_PLAN.md` puts `Preset`/`PresetBundle`/`AppConfig` out of scope, and the
headless path builds its config from JSON profiles directly. The one part that reaches
us is the `print_options()` / `filament_options()` / `printer_options()` key lists, which
gained all 20 new keys — that is what makes them appear in the oracle's footer and
therefore in `footer_parity.py`. Everything else (`86421c637`, `c37132768`, `d782141ca`,
`977a66be3`, `ffc8a3e30`, `7fa6175b4`, `61931d23a`, `ccb7416a6`, `4c1b6445d`, `5ce5e8df3`)
is GUI preset selection, AMS sync and wizard behaviour.

### 13. `Print.{cpp,hpp}` — 140 + 2 — TODO (print owner), mostly validation

`d58d9be07` (wipe-tower-type), `13b08385c` (`precise_z_height` vs `enable_prime_tower`
conflict check), `b919148c6` (warn on hollow base pattern for non-tree supports),
`a254bec6b` (instance collision check), `5c05e036c` (bed/filament compatibility checks
extended to all printers), `a83b005f8` (max-junction-deviation warning only on Marlin),
`eb6da907a` (multi-material wipe-tower crash), `5e30783dc` (organic support base
patterns), plus string fixes. Most of this is `Print::validate()` and warnings, which
change which inputs we *reject*, not what we emit for an accepted input — except
`d58d9be07` and `5e30783dc`.

One change worth calling out: at the old pin `Print.cpp:1481` tested
`is_tree(support_type) && (support_style == smsTreeOrganic || ...)`; v2.3.2:1504
simplifies it to `is_tree(support_type)`. That widens a warning or a code path — the
print owner should read the hunk.

### 14. `PrintObject.cpp` — 16 — TODO (print_object owner)

`f27605eac` (the bridge-direction change from item 5) and `3dc80593b` (brim EFC outline,
item 4). Also `PrintObject.cpp:3365` in v2.3.2 clamps `fuzzy_skin` to `None` when
`fuzzy_skin_point_distance < 0.01 || fuzzy_skin_thickness < 0.001` — paired with the new
`min` on that key.

---

## Tier 3 — reaches us, cannot change output

| Upstream | Lines | Why INERT |
|---|---:|---|
| `EdgeGrid.cpp` | 10 | `9b5190ca3` comments out asserts |
| `PerimeterGenerator.cpp` | 4 | `4b1ddcdc5` repository URL in a comment |
| `MaterialType.cpp` | 1 | `8225d642d` adds the `CoPE` material type to a static table; additive |
| `Geometry.hpp` | 5 | asserts / test scaffolding |
| `Feature/Interlocking/InterlockingGenerator.{cpp,hpp}` | 15 + 8 | `485917461` cancellation hooks, `1aed7dfe5` divide-by-zero guard on invalid config |
| `GCode/ConflictChecker.{cpp,hpp}` | 3 + 3 | preview-only conflict reporting |
| `GCode/ThumbnailData.hpp` | 2 | thumbnails, not ported |
| `GCode/TimelapsePosPicker.cpp` | 39 | timelapse G-code is not ported (only the retractions around it) |
| `MeshBoolean.cpp` | 2 | `1218711ad` non-deprecated CGAL call |
| `TriangleMeshSlicer.cpp` | 11 | `7f36a02f3` cut memory leak |
| `TriangleMesh.{cpp,hpp}` | 4 + 4 | `52c2a85d2` test scaffolding |
| `Model.{cpp,hpp}` | 22 + 1 | Draco format registration + warning fixes |
| `Orient.cpp`, `ModelArrange.hpp` | 2 + 4 | arrange/orient, out of scope |
| `utils.cpp`, `Utils.hpp` | 46 + 4 | recent-file list, log auto-flush |
| `Time.{cpp,hpp}` | 73 + 9 | timestamp formatting for the GUI |
| `Technologies.hpp` | 25 | libvgcode feature flags |
| `ProjectTask.hpp` | 2 | BBL cloud task model |
| `calib.hpp` | 5 | calibration GUI |
| `TriangleSelector.cpp` | 11 | MMU painting, out of scope (AGENTS rule 5) |
| `BuildVolume.{cpp,hpp}` | -34, -2 | libvgcode port removed GUI-side helpers |
| `CMakeLists.txt` | 11 | build system |

## Not in scope at all

`AppConfig.{cpp,hpp}` (187), `Format/DRC.{cpp,hpp}` (192, Draco import),
`Format/bbs_3mf.{cpp,hpp}` (73, the **writer** half plus a path-traversal security fix in
the reader — `be5741d82`; worth a look by the threemf owner even though the writer is out
of scope), `TriangleMeshDeal.{cpp,hpp}` (69, BBS mesh subdivision),
`Clipper2Utils.{cpp,hpp}` + `Clipper2ZUtils.hpp` (404, **new dependency we do not have**;
needed by the multiline-infill work in item 5), `Fill/Lightning/Generator.cpp` (3, counted
in item 5).

---

## Recommended order for the remaining waves

0. **Done since this document was written:** the pin bump itself, the config
   layer (items 9-11), `GCodeProcessor`'s arc discretisation (item 1 — the
   print-time median), `pipeline.rs`'s flush matrix, the fill batch's
   `determine_bridging_angle` deletion, and the whole of the exporter/writer
   half — item 2, item 4, item 7, and the five pieces of item 3 listed under it
   (`wipe_tower_type`, the machine envelope, `eager_lift` +
   `apply_instantly`, power-loss recovery, and the timelapse-stop narrowing).
   The keys item 9 defined that nothing reads have rows in `docs/OPTIONS.md`
   naming the owner of each code half; that table and this list should be read
   together.
1. **`GCodeProcessor` arc discretisation + junction deviation + `extruder_id` machine
   limits** (item 1). Owns the -1.5% time median. Already assigned. It also now
   blocks `file_start_gcode`: two new `ETags` entries and their substitution in
   `finalize` have to land there before the exporter's eight-line emitter can be
   wired without shipping placeholder text into the file.
2. **Clipper2 + multiline infill reconciliation** (item 5). New dependency; establish
   first which revision our existing `multiline` code was ported against.
3. ~~**`Support/*`** (item 6)~~ — done.
4. **The small flow/fan/seam items** (item 8), gated on whether the corpus exercises
   them. `GCode/CoolingBuffer.cpp`'s `29addf5ca` is the one with an owner now that
   the redundant-`F` elimination landed in `gcode/cooling_buffer.rs`.
5. **The rest of item 3**: the wipe-tower interface features (default off),
   `f08cae6c5`'s resonance-avoidance speed re-read, `384251106`'s
   `flush_volumes_matrix` rounding, and the three crash fixes.
6. **`Print::validate` and the warning changes** (item 13). Last: they change what we
   reject, not what we emit.

**One item is blocked on a decision, not on work.**
`print_object_instances_ordering` by `ModelInstance::arrange_order`
(`sort_object_instances_by_model_order`, GCode.cpp:2324-2363) cannot be landed as a
read-only port, and the handoff note that said `_do_export` calls it with
`init_order = true` is wrong: both GCode.cpp call sites (2660, 2724) take the
default `false`, and the only `true` caller is `Print.cpp:934`, inside
`layered_print_cleareance_valid`. That function is unported (it needs
`TriangleMesh::convex_hull_3d`, i.e. qhull), so nothing in this port ever writes
`arrange_order` and every instance holds 0. With every key equal the function's
`std::lower_bound` pass is **degenerate**: the comparator never returns true,
`lower_bound` returns `begin` for every probe, and the `it->first == model_instance`
test passes for exactly one instance — so a faithful read-only port would collapse a
multi-instance ordering to a single instance. Our current "PrintObject list order"
is the correct-by-accident answer and the only safe one until a writer exists.
Landing it needs `Print::validate` to take `&mut self` (upstream uses `const_cast`)
plus a decision about `sequential_print_clearance_valid` at Print.cpp:881, which
writes a *different* order by bounding box and wins when it runs last. The `id:15`
before `id:0` symptom is a separate thing again: it is
`ModelInstance::get_labeled_id()`, i.e. `loaded_id` under
`use_loaded_id_for_label`, and nothing outside upstream's GUI sets that flag.
