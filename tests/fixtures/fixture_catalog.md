# Stage 0 Fixture Catalog

This catalog maps the Stage 0 migration-plan corpus requirements to concrete in-repo fixtures.

## Existing baseline coverage

- Simple cube / straightforward geometry:
  - `tests/fixtures/models/sample_cube.stl`
  - `tests/fixtures/models/sample_cube.obj`
  - `tests/fixtures/generated/sample_cube.3mf`
- Short G-code jobs with mixed command usage:
  - `tests/fixtures/gcode/sample_moves.gcode`
  - `tests/fixtures/gcode/sample_relative_modes.gcode`
  - `tests/fixtures/gcode/sample_arc_moves.gcode`
- Mixed-format machine / process / filament profiles:
  - `tests/fixtures/profiles/machine_mixed_formats.json`
  - `tests/fixtures/profiles/process_mixed_formats.json`
  - `tests/fixtures/profiles/filament_mixed_formats.json`

## Added corpus coverage

- Overhang / support-required geometry:
  - `tests/fixtures/generated/support_overhang_l.stl`
- Bridge-heavy geometry:
  - `tests/fixtures/generated/bridge_span.stl`
- Dense infill / high-detail process profile:
  - `tests/fixtures/profiles/process_dense_detail.json`
- High-detail geometry:
  - `tests/fixtures/generated/high_detail_fins.obj`
- 3MF with metadata:
  - `tests/fixtures/generated/metadata_dual_plate.3mf`
- OBJ multi-volume complexity:
  - `tests/fixtures/generated/multi_volume_columns.obj`
- Long G-code job with mixed command usage:
  - `tests/fixtures/gcode/sample_long_mixed_commands.gcode`

## Generators

- `tests/fixtures/models/generate_sample_cube_3mf.py`
  - Existing minimal 3MF generator for the cube baseline.
- `tests/fixtures/models/generate_stage0_complex_fixtures.py`
  - Generates the richer STL, OBJ, and 3MF fixtures listed above based on the requested output path.
