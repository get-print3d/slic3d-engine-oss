# Fuzzy skin noise displacements measured from OrcaSlicer 2.3.2

Each `M1_P1_fuzzy_external_<noise>.csv` holds 400 fuzzed outer-wall points of the
20 mm calibration cube, sliced by the installed OrcaSlicer 2.3.2 CLI:

```
python tools/orca_oracle.py --out cube.gcode \
    --machine tests/fixtures/accuracy_validation/profiles/machine/Bambu_Lab_P1S_0.4_nozzle.json \
    --process tests/fixtures/accuracy_validation/profiles/process/0.20mm_Standard_BBL_X1C.json \
    --filament tests/fixtures/accuracy_validation/profiles/filament/Generic_PLA.json \
    --set process:fuzzy_skin=external --set process:fuzzy_skin_thickness=0.3 \
    --set process:fuzzy_skin_point_distance=0.8 --set process:fuzzy_skin_noise_type=<noise> \
    tests/fixtures/accuracy_validation/M1_calibration_cube_20mm.stl
```

(`fuzzy_skin_scale = 1`, `fuzzy_skin_octaves = 4`, `fuzzy_skin_persistence = 0.5`,
the defaults.)

`fuzzy_polyline` moves each new point `pa` on a wall edge perpendicular to the
edge by `noise.GetValue(pa.x, pa.y, slice_z) * thickness`. On the cube's straight
outer walls (at ±9.79 mm in object coordinates) that makes the displacement
directly readable from the G-code: for a point on the bottom edge the columns are
`x = pa.x`, `y = -9.79`, `slice_z`, and `displacement = gcode_y + 2 - 128 + 9.79`
(the object is centred at plate (128, 128); the P1S `extruder_offset` writes it
2 mm lower in Y). The other three edges are handled the same way with the sign
the contour's direction gives. Only extruding `G1` points of layers 2 and up
are used, at least 0.79 mm from a corner, and points exactly on the model's own
boundary (|coordinate| = 10 mm) are dropped: those are where the loop was split
against the lower layer for overhang detection, not noise.

The point *positions* along the wall are random upstream (`random_value()` from a
`std::random_device`-seeded engine); the noise *value* at a position is not,
because libnoise's modules use their default seed 0. So these files pin the
noise modules, not the spacing. The G-code prints 3 decimals, so a faithful port
agrees to about a micrometre.
