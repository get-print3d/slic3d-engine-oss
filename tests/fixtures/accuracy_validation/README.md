# Orca Accuracy Validation Fixtures

Ground-truth oracle for the slicer's OrcaSlicer-accuracy tests. Each fixture pairs an STL
(or STL variant) with G-code that OrcaSlicer 2.3.2 produced from a known `.orca_printer`
bundle, so the slicer's layer, filament, path and time output can be compared directly
against OrcaSlicer's.

Consumed by [`tests/acceptance/`](../../acceptance/README.md): `run_accuracy.py` slices every
case in `orca_manifest.json` with the release `slic3d` binary and renders the comparison into
[`docs/ACCURACY.md`](../../../docs/ACCURACY.md). Per-feature path length, feed rate, per-layer
move statistics and print time are all compared there.

## Layout

```
accuracy_validation/
├── M*_*.stl                    Test geometries (M1-M12)
├── MA_P1S_accuracy_test.orca_printer    BBL P1S bundle (P1, P2, P3, P5, P16)
├── MB_Ender3S1_accuracy_test.orca_printer   Creality Ender-3 S1 bundle (P4)
├── MC_P1S_expanded_coverage.orca_printer    BBL P1S bundle (P6..P14, QUO-145)
├── MD_P1S_0.6_nozzle.orca_printer           BBL P1S 0.6mm nozzle bundle (P15, QUO-145)
├── ME_P1S_QUO-219_phase_B_fixtures.orca_printer  BBL P1S bundle (P17..P21, QUO-219)
├── MF_P1S_filament_coverage.orca_printer    BBL P1S bundle (F1..F6 filament, QUO-149)
├── orca-ground-truth/          Gcode produced by Orca for each (model, config)
├── profiles/                   Source Orca profile JSONs (inheritance chain)
├── accuracy_runner.py          Legacy accuracy harness
└── build_orca_bundle.py        Regenerates all four .orca_printer bundles
```

Cases are enumerated in [`tests/acceptance/orca_manifest.json`][4]; the
test matrix is the cross-product of `models` × `configs` restricted to
the entries in `cases`.

[4]: ../../acceptance/orca_manifest.json

## Models

| ID   | Geometry                              | Exercises                                  |
| ---- | ------------------------------------- | ------------------------------------------ |
| M1   | 20mm calibration cube                 | Baseline sanity                            |
| M2   | Column with two overhang shelves      | Overhang / support generation              |
| M3   | Two pillars + bridge span             | Internal-bridge cap on pillar gap          |
| M4   | Hollow thin-wall cylinder             | Perimeter-only regions, thin-wall infill   |
| M5   | Mixed boss + step + rib               | Realistic mixed geometry                   |
| M6   | Tall pillar (QUO-145)                 | Skirt, brim                                |
| M7   | Offset ring (QUO-145)                 | Arachne wall generator, fuzzy skin         |
| M8   | Solid vase cylinder (QUO-145)         | Spiral mode                                |
| M9   | Flat slab (QUO-145)                   | Top/bottom surface patterns                |
| M10  | Dome (QUO-145)                        | Arc fitting, 0.6mm nozzle                  |
| M11  | Twin pillar cap (30mm gap)            | **External** Bridge on truly-separated overhang |
| M12  | Twin pillar cap (50mm gap)            | Paired with M11 — External-Bridge span scaling |

### M11 and M12 — twin pillar cap (QUO-156)

Two 5mm-diameter cylindrical pillars (20mm tall) with no shared base,
topped by a flat cap that overhangs each pillar by 2.5mm on the outside
and bridges the gap between them. Triangle count: 92 each (under the
100-triangle ceiling for accuracy fixtures).

| Model | Pillar gap | Unsupported span | Cap size    |
| ----- | ---------- | ---------------- | ----------- |
| M11   | 30mm       | ~25mm            | 40×10×2mm   |
| M12   | 50mm       | ~45mm            | 60×10×2mm   |

At the cap-bottom layer (Z=20), the slice contains three disjoint
polygons: two pillar discs plus the cap rectangle. The cap's centroid
sits in the X-gap between the pillar disc footprints (e.g. M11 centroid
`(20, 5)` vs. pillar X ranges `2.5..7.5` and `32.5..37.5`), so the
centroid-based overhang classifier unambiguously marks the entire cap
as `External Bridge`, without needing the polygon-difference split that
M2's shelves require (QUO-155).


What M11 + M12 exercise that nothing else in the oracle does:

- **External Bridge on fully-separated geometry.** Before M11, only M3-P1
  had any `; FEATURE: Bridge` filament in the oracle, and M2-P1's bridge
  is partially masked by its centroid landing in a supported region. M11
  makes the "cap centroid is outside every prev-layer contour" path a
  single-data-point regression net.
- **Linear scaling of bridge filament with span.** M11 (30mm gap) and
  M12 (50mm gap) sliced under identical P1 settings let us assert that
  External Bridge filament scales roughly linearly with unsupported
  distance.
- **The `bridge_flow` flow-multiplier plumbing.** M11-P16 re-slices the
  M11 STL with `bridge_flow=1.0` set explicitly. See the caveat under
  *Configs → P16* below.

## Configs

| ID   | Machine             | Change from P1                                        |
| ---- | ------------------- | ----------------------------------------------------- |
| P1   | Bambu Lab P1S       | Baseline: 0.20mm layer, 15% infill, 2 walls, no supports |
| P2   | Bambu Lab P1S       | `layer_height`: 0.20 → 0.10                           |
| P3   | Bambu Lab P1S       | `sparse_infill_density`: 15% → 50%                    |
| P4   | Creality Ender-3 S1 | Entirely different machine (accel/jerk/speed profile) |
| P5   | Bambu Lab P1S       | `enable_support`: 0 → 1                               |
| P6   | Bambu Lab P1S       | `skirt_loops=3` (QUO-145, M6)                         |
| P7   | Bambu Lab P1S       | `brim_type=outer_only`, `brim_width=8` (QUO-145, M6)  |
| P8   | Bambu Lab P1S       | `wall_generator=arachne` (QUO-145, M7)                |
| P9   | Bambu Lab P1S       | arachne + `fuzzy_skin=external` (QUO-145, M7)         |
| P10  | Bambu Lab P1S       | `spiral_mode=1` (QUO-145, M8)                         |
| P11  | Bambu Lab P1S       | surface pattern = concentric (QUO-145, M9)            |
| P12  | Bambu Lab P1S       | surface pattern = hilbertcurve (QUO-145, M9)          |
| P13  | Bambu Lab P1S       | `enable_arc_fitting=0` (QUO-145, M10)                 |
| P14  | Bambu Lab P1S       | `enable_arc_fitting=1`, `resolution=0.01` (QUO-145, M10) |
| P15  | Bambu Lab P1S 0.6mm | 0.6mm nozzle, different machine (QUO-145, M10)        |
| P16  | Bambu Lab P1S       | *M11 only (QUO-156).* `bridge_flow`: (inherited) → 1.0 |

### P16 — caveat on the current `bridge_flow` default

QUO-156 specifies P16 as "`bridge_flow=1.0` override (defaults to
0.95)". The 0.95 value is indeed Orca's generic `fdm_process_common`
default, **but** the BBL P1S inheritance chain bundled here overrides
that:


```
0.20mm_Standard_BBL_X1C       (no bridge_flow)
  ↓ inherits
fdm_process_single_0.20       "bridge_flow": "1"      ← overrides parent
  ↓ inherits
fdm_process_single_common     (no bridge_flow)
  ↓ inherits
fdm_process_common            "bridge_flow": "0.95"   ← the ticket's "default"
```

P1 therefore resolves to `bridge_flow = 1.0` already, which means P16
with `bridge_flow=1.0` produces the same gcode as P1 and the
`M11-P16 / M11-P1 = 1.0 / 0.95` ratio acceptance check in the ticket
cannot hold as written. To actually exercise the plumbing, change P16's
override in `build_orca_bundle.py` to a value that *differs* from 1.0
(e.g. `0.85`) and mirror it in `config_for("P16")` inside
`orca_pipeline_comparison.rs`.

## QUO-149 filament-dependent settings (F1..F6)

Every QUO-115 / QUO-145 / QUO-156 case above uses the same Generic PLA
filament. Filament-level settings that change gcode output have no
ground truth to compare against, so we can land "correct"
implementations of those code paths and silently regress them later.

QUO-149 closes that hole with **isolated single-variable filament
overrides** on the simplest geometry that still produces enough
extrusion to validate filament scaling. Each F-ID flips exactly one
filament setting (mirroring the `M{N}-P{X}` design of "change one
thing at a time") so failures point directly at the responsible code
path. All variants reuse the QUO-115 P1 baseline machine + process —
only the filament changes.

| F-ID | Override                                   | What it validates                                                             |
| ---- | ------------------------------------------ | ----------------------------------------------------------------------------- |
| F1   | `filament_flow_ratio = 0.95`               | 5% linear scale on every E value — baseline calibration math                  |
| F2   | `filament_diameter = 2.85`                 | Volumetric → linear conversion at 2.85mm stock                                |
| F3   | `filament_max_volumetric_speed = 5`        | F-cap kicks in on M1's outer walls (~17 mm³/s default → ~5 → ~143 mm/s cap)   |
| F4   | `filament_retraction_length = [2.0]`       | Filament-level retraction overrides machine default (0.8 on P1S)              |
| F5   | `filament_shrinkage_compensation_xy = 99.5%` (= 0.5% shrinkage compensation) | Post-slice XY scaling: 20mm cube → ~20.1mm coordinates in gcode (QUO-150) |
| F6   | `fan_max_speed=[0]`, `slow_down_layer_time=[8]`, `close_fan_the_first_x_layers=[3]` | ABS-like cooling: M106 + per-layer F slowdowns         |

Slicing matrix (6 slices total): **M1 × {F1, F2, F3, F4, F5, F6}**.

Whole-filament preset swaps (PETG / ABS / TPU end-to-end) are out of
scope here — see QUO-170 for that work.


### Bundle naming

The QUO-149 ticket originally proposed `ME_P1S_filament_coverage.orca_printer`,
but `ME_*` was taken when the QUO-219 phase-B fixture
bundle landed. The QUO-149 bundle is therefore `MF_P1S_filament_coverage.orca_printer`.


## Regenerating the STLs and bundle

```bash
# STLs (stdlib only, no deps)
python tests/fixtures/models/generate_accuracy_test_models.py \
  --output-dir tests/fixtures/accuracy_validation/

# .orca_printer bundles
python tests/fixtures/accuracy_validation/build_orca_bundle.py
```

## Adding M11 / M12 ground-truth cases

These are sliced by hand in OrcaSlicer — the oracle is external by
design, so the workflow is manual.

The slicing matrix for QUO-156 is **three gcodes** across two models:

| Case    | STL                                                           | Orca preset                            |
| ------- | ------------------------------------------------------------- | -------------------------------------- |
| M11-P1  | `M11_twin_pillar_cap.stl`                                     | `P1 Baseline 0.20mm @BBL P1S`          |
| M12-P1  | `M12_twin_pillar_cap_wide.stl`                                | `P1 Baseline 0.20mm @BBL P1S`          |
| M11-P16 | `M11_twin_pillar_cap.stl`                                     | `P16 BridgeFlow 1.0 0.20mm @BBL P1S`   |

1. **Import the bundle.** In Orca: *File → Import → Import
   Configuration Bundle* → select
   `MA_P1S_accuracy_test.orca_printer`. Five process presets attach to
   the `QUO-115 P1S 0.4 nozzle` printer: `P1 Baseline`, `P2 LayerHeight`,
   `P3 Infill50pct`, `P5 SupportsAuto`, `P16 BridgeFlow 1.0`.
2. **Slice each case in the table above.** Export each gcode.
3. **Save the gcodes** into `orca-ground-truth/` following the naming
   convention:

   ```
   M11_P1_twin_pillar_cap_PLA_<MmNNs>.gcode
   M12_P1_twin_pillar_cap_wide_PLA_<MmNNs>.gcode
   M11_P16_twin_pillar_cap_PLA_<MmNNs>.gcode
   ```

   where `<MmNNs>` is the total estimated time reported by Orca
   (matches the pattern used by M1–M5 entries).
4. **Add three entries to `tests/acceptance/orca_manifest.json`**
   under `cases`:

   ```jsonc
   {
     "id": "M11-P1",
     "model": "M11",
     "config": "P1",
     "orca_gcode": "tests/fixtures/accuracy_validation/orca-ground-truth/M11_P1_twin_pillar_cap_PLA_<...>.gcode",
     "baseline": "tests/acceptance/baselines/M11-P1.normalized.json"
   }
   ```

   (and the analogous entries for `M12-P1` → model `M12` / config `P1`,
   and `M11-P16` → model `M11` / config `P16`).
5. **Extract baselines:**

   ```bash
   python tests/acceptance/acceptance_runner.py extract
   ```

   This writes `tests/acceptance/baselines/M11-P1.normalized.json`
   (etc.). The Rust test picks them up automatically on the next run.
6. **Run the pipeline comparison:**

   ```bash
   cargo test --workspace --all-targets --locked \
     --test orca_pipeline_comparison -- --nocapture
   ```

   M11 cases will appear in the result table next to M1–M5.

## Adding F1..F6 ground-truth cases (QUO-149)

Like M11/M12, F-variants are sliced by hand in Orca Slicer — the
oracle is external by design.

The slicing matrix is **six gcodes** across one model:

| Case   | STL                                | Orca preset                               |
| ------ | ---------------------------------- | ----------------------------------------- |
| M1-F1  | `M1_calibration_cube_20mm.stl`     | `F1 FlowRatio 0.95 @P1S`                  |
| M1-F2  | `M1_calibration_cube_20mm.stl`     | `F2 Diameter 2.85 @P1S`                   |
| M1-F3  | `M1_calibration_cube_20mm.stl`     | `F3 MaxVolumetric 5 @P1S`                 |
| M1-F4  | `M1_calibration_cube_20mm.stl`     | `F4 Retraction 2.0 @P1S`                  |
| M1-F5  | `M1_calibration_cube_20mm.stl`     | `F5 ShrinkageXY 0.5 @P1S`                 |
| M1-F6  | `M1_calibration_cube_20mm.stl`     | `F6 ABSCooling @P1S`                      |

1. **Import the bundle.** In Orca: *File → Import → Import
   Configuration Bundle* → select
   `MF_P1S_filament_coverage.orca_printer`. Six filament presets
   attach to the `QUO-149 P1S 0.4 nozzle` printer alongside a
   `P1 Baseline 0.20mm @BBL P1S` process preset.
2. **Slice each case in the table above** with the matching filament
   selected; keep the `P1 Baseline 0.20mm @BBL P1S` process. Export
   each gcode.
3. **Save the gcodes** into `orca-ground-truth/` following the
   F-prefixed naming convention:

   ```
   M1_F1_calibration_cube_20mm_PLA_<MmNNs>.gcode
   M1_F2_calibration_cube_20mm_PLA_<MmNNs>.gcode
   …
   M1_F6_calibration_cube_20mm_PLA_<MmNNs>.gcode
   ```

   where `<MmNNs>` is the total estimated time reported by Orca
   (matches the pattern used by the QUO-115 / QUO-145 entries).
4. **Add six entries to `tests/acceptance/orca_manifest.json`** under
   `cases`, mirroring the QUO-115 / QUO-156 pattern. The accuracy
   runner already keys configs by `F1..F6` and applies
   `filament_overrides` on top of the resolved Generic PLA chain.
5. **Extract baselines and run the pipeline comparison** (same flow
   as M11 / M12 above).

## `profiles/filament/Generic_PLA_System.json` — the filament the oracles actually used

50 of the 56 ground-truth files record `; filament_settings_id = "Generic PLA @System"`:
OrcaSlicer's own library filament (`resources/profiles/OrcaFilamentLibrary/filament/Generic PLA
@System.json` → `base/fdm_filament_pla.json` → `base/fdm_filament_common.json`), not the
bundle's filament preset and not the BBL-derived `filament/Generic_PLA.json` chain the
harness used to slice them with. Only the six `F*` cases used the bundle's filament presets.

`Generic_PLA_System.json` is that chain flattened, from the OrcaSlicer 2.3.2 installation the
corpus was captured with. On the 44 keys it shares with the oracles' config footers it matches
every one. The only output-affecting difference from the old fixture is `slow_down_min_speed`
(10, not 20), which is the cooling-slowdown floor, so it moves print time where the floor binds.

`filament/Generic_PLA.json` stays for the reachability matrix and unit tests, which are not
oracle comparisons.

## The painted-support pair — staged, not yet wired up

`M2_overhang_shelves_tree_control.3mf` and
`M2_overhang_shelves_painted_vertical_enforcer.3mf` are genuine OrcaSlicer 2.3.2
`--export-3mf` projects of `M2_overhang_shelves.stl` on the Ender 3 S1 / 0.20 mm
Standard / Generic PLA fixtures with `support_type = tree(manual)` and
`support_style = tree_strong`. They differ in one thing: the painted copy carries
`paint_supports="4"` on the two vertical triangles of the lower shelf's
`x = -27.5` end wall. `paint_3mf.py` next to them is what added it, and 2.3.2
re-exports the painted project with both attributes byte for byte, so it parsed
the edit rather than copying the file through.

They exist because that pair is the only falsifiable way to reach
`TreeSupport::m_vertical_enforcer_points`: a *vertical* facet projects into
neither slab set, so painting is its only route to the generator, and
`tree(manual)` supports nothing on its own, so the control emits no `Support`
role at all. Measured by the support agent against OrcaSlicer 2.3.2:

| | `;TYPE:Support` sections | filament |
| --- | ---: | ---: |
| control, Orca / ours | 0 / 0 | 3058.18 / 3037.26 mm |
| painted, Orca / ours | 66 / 66 | 3293.59 / 3263.86 mm |

Nothing references them yet. The reachability row that would
(`support_painted_vertical_enforcer`) needs a schema change first:
`run_reachability.py` slices `case["model"]` for **both** the `on` and the `off`
pass (line 198), and this is the first candidate row whose control differs by
*model* rather than by profile — there is no setting that turns painting off. It
needs a `model_off` key honoured on the `off` pass, and the row's `model` must be
a bare filename: `MODELS` is this directory, not a `models/` subdirectory.
