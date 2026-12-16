# Acceptance tests — Orca Slicer oracle

This tier compares the `slic3d` CLI's output against ground-truth gcode produced by
OrcaSlicer (a separate, established slicer). It is **informational** in CI
today — results surface in the PR summary but don't gate merges.

## The one command

```
python tests/acceptance/run_accuracy.py
```

builds `slic3d --release`, re-extracts the oracle baselines, slices all 56
cases and rewrites [`docs/ACCURACY.md`](../../docs/ACCURACY.md) — the accuracy
report.  `--no-build` reuses an existing binary; `--report-only` just re-renders
the report from the last run's `output/acceptance-rust.json`.

Each case's generated G-code is kept at `output/our-gcode-<case>.gcode` so a
finding can be re-checked by hand against the matching ground-truth file.

Phases live in [`acceptance_runner.py`](./acceptance_runner.py):

| Phase | Purpose |
| --- | --- |
| `extract` | Parse Orca gcode headers/footers into normalized JSON baselines (written to `baselines/`). Run first. |
| `compare-estimator` | Run the C++ time estimator on the Orca gcode files themselves and check the estimator's time against Orca's `; total estimated time:`. Does not require filament profiles. |
| `compare-slicer` | Run the Rust slicer (`slic3d` CLI from `crates/slic3d`) on the STLs and check `filament_used_mm` / `layer_count` against the Orca baseline. Requires STL, process, machine, and filament profile JSONs to be present on disk. |
| `generate-md` | Re-render `output/acceptance-rust.md` from a previous run's JSON. |

`extract_bundle_profiles.py` unpacks the QUO-145 coverage presets (P6..P15) out
of the `.orca_printer` bundles into `profiles/`; without them 15 of the 56
ground-truth files have no case and the run silently covers only 41.

## Filament profile provisioning

Every case in [`orca_manifest.json`](./orca_manifest.json) points at a leaf
filament JSON under `tests/fixtures/accuracy_validation/profiles/…`. The
engine resolves the `inherits` chain itself
(`slic3r-core` profile loader, `load_profile_with_inherits`)
so the manifest references leaf files directly, not pre-merged ones.

The ground-truth gcode for every case was sliced by Orca with
`filament_settings_id = "Generic PLA @System"` (visible in each gcode
footer). The manifest therefore points at `Generic_PLA.json` for both
machines — **not** a vendor-branded preset like `Bambu_PLA_Basic_…` or
`Creality_Generic_PLA`, which would diverge from what the oracle actually
used. See QUO-154 / QUO-185.

The `.orca_printer` bundles checked in under
`tests/fixtures/accuracy_validation/` (MA, MB, MC, MD) are the artifacts
the human oracle imports into OrcaSlicer before slicing; they are
built by [`build_orca_bundle.py`](../fixtures/accuracy_validation/build_orca_bundle.py)
from the same leaf JSONs the manifest points at. CI does **not** unpack
them — it reads the leaf JSONs directly.

## Adding a new case

1. Add the model STL under `tests/fixtures/accuracy_validation/` and point
   a `models[]` entry at it.
2. If the case needs a new config, add a `configs[]` entry with process /
   machine / filament leaf paths. Reuse existing leaves where possible.
3. Drop the Orca-sliced ground-truth gcode under
   `tests/fixtures/accuracy_validation/orca-ground-truth/` and add a
   `cases[]` entry with its `orca_gcode` and `baseline` paths.
4. Run `python3 tests/acceptance/acceptance_runner.py extract` locally to
   regenerate the baseline JSON.

## Strict mode (QUO-185)

`compare-slicer` accepts `--strict`. In strict mode a missing STL or
profile JSON is a fatal error (non-zero exit) instead of a per-case SKIP.
CI runs with `--strict` so the job fails loudly if the manifest and the
fixtures tree drift apart — before QUO-185 every case was silently
skipped because the manifest referenced profile filenames that weren't
checked in, and nobody noticed for months.

Run without `--strict` locally if you're iterating on a subset of cases.

## Bundle preset names

Every oracle was sliced from a *user* preset inside an `.orca_printer` bundle,
and `build_orca_bundle.py` renames what it packs: the P1S machine fixture is
`QUO-115 P1S 0.4 nozzle` in bundle MA, `QUO-145 …` in MC and `QUO-149 …` in MF,
while the fixture JSON says `Bambu Lab P1S 0.4 nozzle`. The name is therefore a
property of the **config**, not of the file, and each `configs[]` entry carries
a `bundle_preset_names` block (read back out of that config's own ground-truth
footer) which `flatten_like_orca_bundle` stamps into the flattened copy. Without
it the footer's `print_settings_id`, `printer_settings_id` and
`print_compatible_printers` carry the vendor names and disagree with the oracle
on 46 cases. `--strict` fails a config that has no block.

## Which plate the corpus was captured on

`wipe_tower_x` / `wipe_tower_y` are per-plate vectors, and the footer prints
each twice: once as `get_at(plate_index)` and once serialized in full. 24 cases
were captured on a plate other than the first, so each case carries a
`plate_index` — the index whose element equals the scalar the oracle printed.
`footer_parity.py --check` validates every one of them against its own ground
truth. The index is not uniquely determined (242.357 sits at 1, 3 and 4 on 18 of
the 24), and it does not need to be: these are single-filament cases, the wipe
tower is never printed, so the footer echo is the only place the plate index is
observable and any index that selects the right element is equivalent. The
engine still returns a hardcoded 0 (`print/wipe_tower.rs`), which is the one
remaining footer-parity row.

## Shrinkage (F5) is not reachable from the oracle

`M1-F5` is named for XY shrinkage compensation and tests none. Its preset set
`filament_shrinkage_compensation_xy`, a key OrcaSlicer 2.3.2 does not have — the
XY key is `filament_shrink` (`PrintConfig.cpp:2479`), only the Z key is spelled
`filament_shrinkage_compensation_z` — so OrcaSlicer dropped it, the ground-truth
footer reads `filament_shrink = 100%`, and the case is the F-series control
(925 s against M1-P1's 926 s). The fixture now pins both keys to 100% and says
so; `footer_parity.py` catches any drift.

Raising the value does not produce a shrinkage case, because **the 2.3.2
headless CLI never applies the compensation**. `Print::apply` asks for
`shrinkage_compensation()` at `PrintApply.cpp:1513`, which goes through
`Print::extruders()` → `object_extruders()` → `m_objects`
(`Print.cpp:3574-3607`, `442-450`); `m_objects` is only assigned at
`PrintApply.cpp:1572`, 59 lines later, and was cleared at 1283/1357. On a
one-shot CLI slice it is empty, `has_same_shrinkage_compensations()` returns
false and the compensation collapses to `Vec3d::Ones()`. In the GUI the
background processor has already applied once, so the second apply sees a
populated `m_objects` and the setting works — which is why it looks fine there.

Measured with the installed 2.3.2 (`tools/orca_oracle.py`, M1 cube, F5 presets):

| `filament_shrink` | footer | filament used | cube XY |
| --- | --- | ---: | ---: |
| 99.5 % | `99.5%` | 1221.05 mm | 19.58 mm |
| 90 % | `90%` | 1221.04 mm | 19.58 mm |

An 11 % XY scale-up would move filament by roughly a fifth and the walls by
2 mm. Nothing moves. So covering the shrinkage *geometry* needs a GUI capture,
not `orca_oracle`; until there is one, no corpus case exercises
`Print::shrinkage_compensation()`, and this port does not apply it either.

### Not applying it is faithful, not a gap (checked 2026-10-12)

The port does implement both halves — `Print::has_same_shrinkage_compensations()`
and `Print::shrinkage_compensation()` (`print/mod.rs`, from Print.cpp:3574-3608)
— and `Print::apply` reads the value over the object list as it stands on entry,
before the new `PrintObject`s are built (`print/apply.rs`, with a comment saying
so). On a one-shot slice that list is empty, so `extruders()` is empty,
`has_same_shrinkage_compensations()` returns false on its first guard and the
compensation collapses to `Vec3d::Ones()` — the same chain upstream's CLI walks,
for the same reason.

Measured both sides on M1 with the F1 profiles, `filament_shrink` at 100 % and at
90 %:

| | 100 % | 90 % | differing G/M/T lines |
| --- | ---: | ---: | ---: |
| OrcaSlicer 2.3.2 CLI | 1184.63 mm | 1184.63 mm | **0** |
| this port | 1184.6276 mm | 1184.6276 mm | **0** |

Both echo `filament_shrink = 90%` in the footer and neither moves a single
coordinate. So this is not a port gap, and "fixing" it would put us *ahead* of
the CLI we are measured against. If the geometry ever needs covering it needs a
GUI capture (where the second `apply` sees a populated `m_objects`), and the fix
would then be to reproduce whatever the GUI does, not to apply the compensation
unconditionally.

One narrow ordering difference is worth knowing about, and it is unreachable
from either front end today. Upstream reads `shrinkage_compensation()` at
PrintApply.cpp:1513, which is *after* step 1 may have cleared `m_objects`
(PrintApply.cpp:1283 and 1357, the "kill everything" branch taken when the
model id changes); this port reads it before that point. Re-applying one `Print`
to a *different* model would therefore give us the old objects' compensation
where upstream gives `Ones()`. The CLI builds a fresh `Print` per slice and the
GUI's edit loop keeps the same model id, so neither reaches it.

## M4-P4: the oracle is not reproducible on this case

`M4-P4` carries the corpus's worst print-time error (+2.2 %), and it is not a
port defect to chase. The error is entirely travel, all of it on the 199 layer
transitions, and it is seam placement: `M4` is a rotationally symmetric 48-gon
tube, so every seam candidate has the same corner angle, no overhang and no
embedding, and visibility alone decides. On a symmetric part that visibility is
Monte-Carlo noise over a flat field — 30000 random mesh samples, 25 rays each —
with an amplitude of about 0.08 against a candidate spread of the same order.
`align_seam_points` takes the global argmin over every candidate of every layer
and freezes it for the whole print, so the seam angle is decided by which noise
sample happened to come out lowest, and the aligned column is 135° away from the
oracle's for want of one sample.

Re-slicing with the installed OrcaSlicer 2.3.2 (`tools/orca_oracle.py`) shows
the oracle doing the same thing, on the same STL and the same presets:

| Z rotation of the model | OrcaSlicer 2.3.2 | ours |
| --- | ---: | ---: |
| −48.749985° (what the harness bakes in) | 1217 s (20m17s) | 1320.5 s |
| −48.750000° | 1089 s (18m09s) | 1298.2 s |
| −48.749900° | 1318 s (21m58s) | 1320.5 s |
| the corpus capture, nominally −48.749985° | **1291 s (21m31s)** | 1320.5 s |

(Measured 2026-10-12. Our column is `total_time_seconds`, which is the basis the
runner compares for this case; it drifts by a few tenths of a second as the
exporter changes, so compare the spread, not the last digit.)

A rotation change of 1.5e-5 degrees moves the oracle's own answer by 10 %. The
corpus file's 21m31s is one draw; reproducing it needs the exact object
transform the GUI held, which the corpus does not carry — the harness bakes the
arrange rotation into a copy of the STL in `float`, where the GUI keeps the STL
and applies `trafo_centered()` in `double` inside `its_transform`, so the vertex
bits differ and the noise is re-rolled. `--rotate` on the 2.3.2 CLI, which would
let us apply the rotation the GUI's way, segfaults.

`M4-P1`, `M4-P3` and `M4-P5` are the control: same mesh, same transform, same
`seam_position = aligned`, therefore the same mesh-sample visibility, and their
seam coordinates match the oracle's exactly. What differs in P4 is the wall
count (two external perimeters under the Creality width), which puts the
candidates at different radii and re-samples the same noisy field.

So this case's time bounds what the corpus can measure, not what the port gets
wrong. Do not widen the tolerance to hide it and do not tune the seam placer to
hit it; if it needs closing, it needs the capture's project file.

## The F-series ground truth: a `connect_infill` tie, not a port defect

All six `M1-F*` captures carry 36787.8 mm of extrusion over 396 extrusion paths;
`M1-P1`'s and `M1-P5`'s captures, a fresh re-slice of the same model through the
installed 2.3.2 CLI, and this port all carry 36762.1 mm over 431 — 0.07 % more
extrusion in 35 fewer paths. It is inside tolerance on all six cases, which is
why it went unnoticed. It is **not** a geometry or path-splitting defect in the
port, and there is nothing to fix. Measured 2026-10-12.

### The infill lines are identical; only the boundary connectors differ

Comparing the two captures layer by layer and path by path (not in totals), the
difference is confined to two features and to the layers that carry them:

| layers | feature | `M1-P1` / CLI / ours | all six `M1-F*` |
| --- | --- | ---: | ---: |
| 4-11, 32-38, 59-65, 86-93 | Sparse infill | 2 paths, 147.571 mm | 1 path, 148.458 mm |
| 2, 3, 97, 98, 99 | Internal solid infill | 3 paths, 895.023 mm | 2 paths, 894.849 mm |

On layer 4 the multiset of extrusion *segments* is the same nine 45° crosshatch
lines on both sides, to the last printed digit. Every differing segment is a
connector or an anchor lying **on the boundary contour**:

```
only in P1: (137.007,130.862)-(137.007,135.007)   4.145   right wall
            (137.007,122.572)-(137.007,126.717)   4.145   right wall
            (123.138,116.993)-(127.283,116.993)   4.145   bottom wall
            (131.428,116.993)-(135.573,116.993)   4.145   bottom wall
            + three truncated 1.629 mm anchors at the four chain ends
only in F1: (132.862,135.007)-(137.007,135.007)   4.145   top wall
            (137.007,126.717)-(137.007,130.862)   4.145   right wall
            (137.007,118.427)-(137.007,122.572)   4.145   right wall
            (118.993,116.993)-(123.138,116.993)   4.145   bottom wall
            (127.283,116.993)-(131.428,116.993)   4.145   bottom wall
            + one truncated 1.628 mm anchor
```

P1 takes 7 arcs and splits the fill into two chains with four anchor stubs; F1
takes 8 and emits one chain with two. Both pairings are over the *same* line
endpoints, shifted by one: the pairing parity differs.

### Why the parity is arbitrary

`Fill::connect_infill` (`FillBase.cpp:1578`) collects one arch per infill end
point — the contour run from it to its CCW neighbour — sorts them by arc length
with `std::sort` (`FillBase.cpp:1698`) and greedily takes each arch whose
two ends are not yet consumed.

On a square with 45° lines at a uniform spacing **every arch is exactly the same
length** (4.145 mm here: the line spacing divided by sin 45°). The sort key ties
for all of them, `std::sort` is not stable, and the order it leaves equal arches
in decides which arches the greedy pass consumes — and therefore the pairing
parity and the number of chains. The crosshatch main diagonal makes this sharp:
its end points are the boundary's own corners, so the corner end point has two
candidate arches of equal length, one along each wall, and whichever is sorted
first wins.

Demonstrated, not inferred. Replacing the one line that sorts the arches
(`fill_base.rs`, `msvc_sort_by`) with a stable sort over the arch list
*reversed* — i.e. flipping only the tie order, changing no geometry — moves this
port's M1-F1 output from 431 paths / 36762.1 mm to **403 paths / 36786.9 mm**,
against the capture's 396 / 36787.8. Layer 4's sparse infill then matches the
`M1-F1` capture's 19 segments and 148.458 mm **exactly**, and the 30 differing
layers collapse to 9. Flipping all ties is not the exact permutation the
capture's run produced, which is why 4 sparse layers over-correct; the point is
that one tie order yields the P captures and another yields the F captures from
identical input.

### How sensitive it is

The oracle itself is chaotic here. Perturbing the M1 STL's vertex coordinates by
a *single float32 ULP* (≈2 nm, four orders of magnitude below the G-code's own
3-decimal precision) and re-slicing with the installed 2.3.2:

| M1 STL | OrcaSlicer 2.3.2 paths | extrusion |
| --- | ---: | ---: |
| as checked in | 431 | 36762.1 mm |
| +1 ULP | 456 | 36739.9 mm |
| −1 ULP | 529 | 36675.1 mm |
| +4 ULP | 448 | 36747.0 mm |

A 2 nm change moves the path count by 25-98 and the extrusion by up to 0.24 % —
several times the 0.07 % that separates the P and F captures. Re-running the
same slice is byte-identical on every motion line, so the slicer is
deterministic; it is the *input bits* the result is chaotic in.

### What the hidden variable was

Not a config key. Every `M1-F*` case uses the **same process and machine profile
files** as `M1-P1`; only the leaf filament differs. Diffing the captured
`CONFIG_BLOCK`s, exactly thirteen keys differ from `M1-P1` in all six F
captures, and not one of them can reach path geometry:
`complete_print_exhaust_fan_speed`, `during_print_exhaust_fan_speed`,
`filament_adhesiveness_category`, `filament_end_gcode`, `filament_ids`,
`filament_settings_id`, `filament_start_gcode`, `print_compatible_printers`,
`printer_settings_id`, `required_nozzle_HRC`, `slow_down_min_speed`,
`supertack_plate_temp`, `supertack_plate_temp_initial_layer`.

And the config is not the variable: re-slicing M1 through the installed 2.3.2
CLI with **F1's own three profiles** reproduces the P-series output — 431 paths,
36762.1 mm — not F1's. So the MF-bundle capture session differed from the MA one
in something downstream of the presets and upstream of `connect_infill`: the
order the infill polylines came out of `intersection_pl`, which is what the
arches are built from, and which turns on the boundary contour's vertex order
and so on the object's exact transform bits. The 3MF project files the captures
were sliced from would pin it; the corpus does not carry them.

### Verdict

Same shape as `M4-P4`: **those six captures are not reproducible from what the
corpus records**, and the 0.07 % is the measurement's noise floor on a
rotationally symmetric part, not the port's error. Do not tune the fill chainer
to hit it. Do not widen the tolerance to hide it either — it already passes.

Two residues are worth keeping in view, neither a defect:

* A 0.174 mm two-segment solid-infill sliver in the model's corner
  (`; LINE_WIDTH: 0.4426`, at 118.998,117.048) is emitted by `M1-P1`, by the
  2.3.2 CLI and by this port on five layers, and by none of the F captures.
  It survives the tie-order flip, so it is a second, independent
  epsilon-decided feature; it accounts for 0.87 mm of the residual.
* Against the CLI re-slice this port agrees exactly on path count and on total
  extrusion (431 / 36762.1 mm) and on every layer's path count and length, but
  166 of 8510 XY motion lines still differ — localized point-order differences
  inside those same two corner slivers, plus the reported `; LINE_WIDTH` of the
  sliver (0.442592 against 0.442594) and its feedrate (9481.459 against
  9481.412). Those three are separate, sub-rounding items and are not in the
  fill chainer.

## What the corpus does and does not measure on an Ender 3 S1

Exactly one `configs[]` entry, `P4`, uses a Creality machine
(`creality_machine/Creality_Ender3_S1_0.4_nozzle.json`), so the Ender baseline is
five cases: `M1-P4`, `M2-P4`, `M3-P4`, `M4-P4`, `M5-P4`. Any other Ender-based
test in the tree — `support/tests.rs` has several — runs on profile leaves no
oracle case covers.

What those five do say, measured 2026-10-12, is that the Ender profile chain
itself is not off:

| case | oracle | ours | delta |
| --- | ---: | ---: | ---: |
| `M1-P4` | 1330.59 mm | 1330.53 mm | −0.004 % |
| `M2-P4` | 3023.48 mm | 3023.67 mm | +0.006 % |
| `M3-P4` | 1651.59 mm | 1651.59 mm | −0.000 % |
| `M4-P4` | 1669.20 mm | 1669.20 mm | +0.000 % |
| `M5-P4` | 4686.96 mm | 4686.96 mm | +0.000 % |

Median +0.000 %, worst case 0.006 %, all five sliced from an **STL** through the
`slic3d` CLI. So a filament gap of order 1 % on an Ender fixture is not the
profile chain and not a generic defect in the STL input path; it is that
fixture's own process leaves, its overrides or its part. Before blaming either,
re-measure the same part against `tools/orca_oracle.py` with the *same*
flattened leaves the CLI was given — the fixture process leaves under
`creality_process/` are known to disagree with OrcaSlicer on at least one option
(`initial_layer_speed`, see the note in `print/wipe_tower_tests.rs`), and a
disagreement there moves filament without moving any geometry.
