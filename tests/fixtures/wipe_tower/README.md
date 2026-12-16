# Wipe tower oracle fixtures

Multi-material ground truth for the wipe tower port (`gcode/wipe_tower.rs`,
`print/wipe_tower.rs`). The 56-case accuracy corpus is single-extruder only.

## `two_cubes_P1S_PLA_PLA_prime_tower.gcode`

OrcaSlicer 2.3.2 (Windows build, CLI), 2026-09-16. Two 20 mm calibration cubes on
a Bambu Lab P1S 0.4, the first on filament 1 and the second on filament 2 (both
Generic PLA, filament 2 coloured `#FF0000`, so the CLI derives
`flush_volumes_matrix = 0,64,120,0`), prime tower on, 100 layers, 100 tool
changes. Regenerate with:

```
python tools/orca_oracle.py --out tests/fixtures/wipe_tower/two_cubes_P1S_PLA_PLA_prime_tower.gcode \
  --machine tests/fixtures/accuracy_validation/profiles/machine/Bambu_Lab_P1S_0.4_nozzle.json \
  --process tests/fixtures/accuracy_validation/profiles/process/0.20mm_Standard_BBL_X1C.json \
  --filament tests/fixtures/accuracy_validation/profiles/filament/Generic_PLA.json \
  --filament tests/fixtures/accuracy_validation/profiles/filament/Generic_PLA.json \
  --set 'filament2:filament_colour=["#FF0000"]' --filament-ids 1,2 \
  tests/fixtures/accuracy_validation/M1_calibration_cube_20mm.stl \
  tests/fixtures/accuracy_validation/M1_calibration_cube_20mm.stl
```

The CLI arranged the cubes at x = 117 and x = 139 (y = 128) and placed the tower
at `wipe_tower_x = 165`, `wipe_tower_y = 239.357`. The G-code's own
`; CONFIG_BLOCK` is what the tests load as the config.

`gcode::wipe_tower::tests::the_bbl_generator_matches_the_orca_oracle_line_for_line`
matches all 4375 tower lines of this file (after re-applying the exporter's
`post_process_wipe_tower_moves` transform, and comparing effective feedrates,
because the exporter drops an `F` equal to the running feedrate).

## `two_cubes_Ender3S1_semm_PLA_PLA_prime_tower.gcode`

The same two cubes on the Creality Ender-3 S1 fixture profiles, which is not a
Bambu Lab printer, so OrcaSlicer uses the Prusa-style `WipeTower2`: single-extruder
multi-material on, prime tower on, purge in the prime tower, ramming and cooling
moves. Regenerate with the command above, swapping the profile trio for
`creality_machine/Creality_Ender3_S1_0.4_nozzle.json`,
`creality_process/0.20mm_Standard_Creality_Ender3S1.json` and
`creality_filament/Generic_PLA.json` (twice), and adding
`--set machine:single_extruder_multi_material=1 --set process:enable_prime_tower=1`.

`gcode::wipe_tower2::oracle_tests` matches all 7123 tower moves, E exactly; 20
never-skip travels differ by 0.001 mm in the third decimal (see the test).

## `two_cubes_Ender3S1_semm_priming_PLA_PLA_prime_tower.gcode`

The Ender-3 S1 case again with `single_extruder_multi_material_priming` on, which
is the only fixture that reaches `WipeTower2::prime`: before the first layer both
filaments are primed in a strip along the front edge of the bed, between
`; CP PRIMING START` and `; CP PRIMING END` (lines 58-299), and the file ends up
with two more tool changes than the non-priming one. OrcaSlicer 2.3.2 (Windows
build, CLI), 2026-09-16. Regenerate with the Ender-3 S1 command above plus:

```
  --set process:single_extruder_multi_material_priming=1
```

It uses the same two cubes, positions and tower position as the non-priming Ender
file, so the two differ only by the priming. Its own footer reads
`; filament used [mm] = 8507.25, 7442.51` against the non-priming file's
`8330.66, 7312.85`.

**This is the fixture that showed why the flush matrix must not be given
pre-multiplied.** `WipeTower2::prime` purges `wipe_volumes[i][j]` *unmultiplied*
(Print.cpp:3320-3335 hands the matrix straight to the constructor), while a tool
change multiplies the same number by `flush_multiplier` (Print.cpp:3363-3364).
Overriding with the footer's already-multiplied `0,32,88,0` at a multiplier of 1
matches every tool change and under-purges the priming -- it was what made
filament 1 come out 8418 mm against the oracle's 8507.

**No case overrides the matrix any more.** `pipeline.rs` derives it from the two
filament colours through `flush_vol_calc::calc_flush_volumes_matrix`, as
OrcaSlicer's own CLI does, so the three `print::wipe_tower_tests` cases pass only
the colours. That is both less fixture and more accurate: the P1S case went from
5191.04 mm to **5191.94 mm** against an oracle of 5191.95, and its filament
tolerance is now 1e-5 where it was 5e-4. The Ender pair sits at 3.6e-4, pinned at
5e-4. `flush_vol_calc::oracle_tests::the_ender3s1_matrix_is_orcaslicers` still
pins that the derived matrix is OrcaSlicer's `0,107,293,0`.

## Reading these files back as a config

`GCode::append_full_config` writes `flush_volumes_matrix` already multiplied by
`flush_multiplier` (GCode.cpp:5107-5130). `Print` multiplies the matrix itself, so
`gcode::wipe_tower::test_oracle::oracle_dynamic_config` divides it back out; loading
the CONFIG_BLOCK verbatim applies the multiplier twice.

## Slicing the same prints with `slic3d`

The CLI takes both cases end to end (`print::wipe_tower_tests::the_*_cli_export_matches_the_orca_oracle`
run exactly these through `pipeline::slice_to_gcode_ex`):

```
F=tests/fixtures/accuracy_validation; P=$F/profiles; M=$F/M1_calibration_cube_20mm.stl
slic3d --stl $M --stl $M --machine $P/machine/Bambu_Lab_P1S_0.4_nozzle.json   --process $P/process/0.20mm_Standard_BBL_X1C.json   --filament $P/filament/Generic_PLA.json --filament $P/filament/Generic_PLA.json   --object-filament 1 --object-filament 2 --object-position 117,128 --object-position 139,128   --set "filament_colour=#F2754E;#FF0000" --set flush_volumes_matrix=0,64,120,0 --set flush_multiplier=1   --set wipe_tower_x=165 --set wipe_tower_y=239.357 --set "curr_bed_type=High Temp Plate"   --json-output p1s.json --output p1s.gcode

slic3d --stl $M --stl $M --machine $P/creality_machine/Creality_Ender3_S1_0.4_nozzle.json   --process $P/creality_process/0.20mm_Standard_Creality_Ender3S1.json   --filament $P/creality_filament/Generic_PLA.json --filament $P/creality_filament/Generic_PLA.json   --object-filament 1 --object-filament 2 --object-position 110,121 --object-position 110,99   --set "filament_colour=#F2754E;#FF0000" --set flush_volumes_matrix=0,32,88,0 --set flush_multiplier=1   --set wipe_tower_x=61 --set wipe_tower_y=205.632 --set single_extruder_multi_material=1   --set enable_prime_tower=1 --set "curr_bed_type=High Temp Plate" --set initial_layer_speed=30   --json-output ender.json --output ender.gcode
```

What the overrides stand in for, none of which is part of libslic3r:

* the object and tower positions are OrcaSlicer's `arrange` (the Ender-3 S1 CLI put
  filament 1's cube at (110, 121) and filament 2's at (110, 99));
* the flush matrix is what the OrcaSlicer CLI derives from the filament colours
  (`FlushVolCalculator`, not ported). The files carry it already multiplied by
  `flush_multiplier` (and rounded, upstream 384251106), so it is given with a
  multiplier of 1;
* `initial_layer_speed = 30`: the Ender-3 S1 process leaf sets this float to `"35%"`.
  OrcaSlicer falls back to the option default (30); this port's profile loader keeps
  the parent profile's 15, which also halves the tower's first-layer feedrates.

Measured with the same G-code processor on both files (the processor reproduces the
oracles' own `; filament used [mm]` footers to the hundredth):

| | P1S (`WipeTower`) | Ender-3 S1 (`WipeTower2`) |
|---|---|---|
| filament 1, mm (ours / OrcaSlicer) | 5191.04 / 5191.95 | 8327.50 / 8330.66 |
| filament 2, mm | 4415.27 / 4416.18 | 7309.71 / 7312.85 |
| model time, s | 10316.4 / 10310.5 | 8441.1 / 8448.6 |
| filament changes | 100 / 100 | 100 / 100 |
| tower lines equal | 4375 of 4375 | 7123, 48 travels 0.001 mm off |
| layers with the same feature and tool order | 99 of 100 | 99 of 100 |

Both fixtures regenerate with the commands above (2026-09-16 21:24): the P1S file is
identical apart from its timestamp and model label ids, the Ender-3 S1 file differs only in object ids
and where two `M73` progress lines fall.
