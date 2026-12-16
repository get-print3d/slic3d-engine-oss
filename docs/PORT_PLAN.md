# Port plan

Reference: `third_party/OrcaSlicer/src/libslic3r` at tag `v2.3.2` (~244k lines incl. subdirs).
In-scope headless FDM path is roughly 90k lines. Out of scope: SLA (8k), GUI helpers,
arrange/libnest2d, Emboss, CutSurface, Measure, TriangleSelector/MMU segmentation, calib,
AppConfig/Preset/PresetBundle, GCodeSender, thumbnails.

## Pipeline entry points (what the C++ wrapper calls)

```
Model::read_from_file            Format/{STL,3mf,OBJ}.cpp, Model.cpp
FullPrintConfig::defaults()      PrintConfig.cpp
DynamicPrintConfig::set_deserialize   Config.cpp   (JSON profile overlay)
Print::apply(model, config)      PrintApply.cpp
Print::validate()                Print.cpp
Print::process()                 Print.cpp, PrintObject.cpp
  posSlice                       PrintObjectSlice.cpp, TriangleMeshSlicer.cpp, Slicing.cpp
  posPerimeters                  PerimeterGenerator.cpp, Arachne/*
  posEstimateCurledExtrusions    Support/SupportSpotsGenerator.cpp
  posPrepareInfill               PrintObject.cpp (prepare_infill, surface detection, bridges)
  posInfill                      Fill/*
  posIroning                     Fill/Fill.cpp
  posDetectOverhangsForLift      PrintObject.cpp
  posSupportMaterial             Support/{SupportMaterial,TreeSupport,TreeSupport3D,SupportCommon}.cpp
  posSimplifyPath/Wall/Infill    PrintObject.cpp
  psWipeTower/psToolOrdering     GCode/{ToolOrdering,WipeTower}.cpp
  psSkirtBrim                    Brim.cpp, Print.cpp
Print::export_gcode              GCode.cpp, GCodeWriter.cpp, GCode/{CoolingBuffer,SeamPlacer,
                                 AvoidCrossingPerimeters,SpiralVase,PressureEqualizer,FanMover,
                                 PostProcessor}.cpp, PlaceholderParser.cpp
GCodeProcessor (time/volume)     GCode/GCodeProcessor.cpp
```

## Waves

Each wave contains subsystems that depend only on earlier waves, so items inside a wave
can be ported in parallel.

### Wave 0 — foundation (done by the maintainer before fan-out)
- `libslic3r.rs`: coord_t, scaling factor, EPSILON, RESOLUTION constants, SlicingError.
- Crate skeleton, module stubs, ledger.

### Wave 1 — independent leaves
| Item | Upstream | Rust | Notes |
|---|---|---|---|
| Clipper | deps_src/clipper/clipper.{hpp,cpp} | crate `slic3r-clipper` | Boost license. Both plain and `_Z` variants. Port `tests/libslic3r/test_clipper_offset.cpp`. |
| Geometry | Point, Line, MultiPoint, Polygon, Polyline, ExPolygon, BoundingBox, Geometry.cpp, Geometry/{ConvexHull,Circle}, MutablePolygon, EdgeGrid | `point.rs` .. `edge_grid.rs` | Voronoi-dependent parts (Geometry/Voronoi*, MedialAxis) deferred to wave 3 via `boostvoronoi`. Port `test_geometry`, `test_polygon`, `test_mutable_polygon`. |
| admesh + mesh | deps_src/admesh/*, TriangleMesh.{hpp,cpp}, Format/STL.cpp, Format/OBJ.cpp+objparser | crate `slic3r-admesh`, `triangle_mesh.rs`, `format/{stl,obj}.rs` | `its_*` indexed-triangle-set helpers. Port `test_stl`, `test_indexed_triangle_set`. |
| Config | Config.{hpp,cpp}, PrintConfig.{hpp,cpp} | `config.rs`, `print_config.rs` | The full option table (~10k lines of definitions) incl. defaults, enums, and `set_deserialize` string parsing. JSON profile overlay as the wrapper does it. Port `test_config`. |
| G-code processor | GCode/GCodeProcessor.{hpp,cpp}, GCode/GCodeProcessor time-estimator internals | `gcode/gcode_processor.rs` | Standalone: parses G-code text and yields times/volumes. Validate against `; total estimated time` in `tests/fixtures/accuracy_validation/orca-ground-truth/*.gcode`. |
| Flow/extrusion | Flow.{hpp,cpp}, ExtrusionEntity*.{hpp,cpp}, ExtrusionRole | `flow.rs`, `extrusion_entity*.rs` | Depends on geometry, so starts once geometry API lands. |

### Wave 2 — slicing core
ClipperUtils (+ClipperZUtils), Surface/SurfaceCollection, TriangleMeshSlicer, Slicing (layer
height profile), Layer/LayerRegion, PrintRegion, Model, Format/3mf (read-only subset:
mesh + transforms), PrintBase/Print/PrintObject/PrintApply/PrintObjectSlice, ElephantFootCompensation,
Algorithm/RegionExpansion, ShortestPath, Format/bbs_3mf reader subset.

### Wave 3 — toolpaths
PerimeterGenerator (classic + Arachne), Arachne/* (+ Geometry/Voronoi* via `boostvoronoi`),
Fill/* (Rectilinear family, Concentric, Honeycomb, 3DHoneycomb, Gyroid, Adaptive/Cubic,
Lightning, PlanePath family, CrossHatch, TPMS), Support/* (classic, tree, 3D tree,
SupportSpotsGenerator), Brim, Skirt.

### Wave 4 — G-code export
GCodeWriter, GCode.cpp (export loop), CoolingBuffer, SeamPlacer, AvoidCrossingPerimeters,
ToolOrdering, WipeTower (single-extruder no-op path first), SpiralVase, PressureEqualizer,
FanMover, PlaceholderParser (needed for start/end G-code macros in profiles), PostProcessor.

### Wave 5 — pipeline and acceptance
`pipeline.rs` glue, `slic3d` CLI parity, `tests/acceptance` runner pointed at the Rust binary,
tighten tolerances toward exact G-code match.

## Numerical fidelity notes
- Scaled coords are `i64`; upstream switches the scaling factor for beds > 2147 mm.
- `Point(double,double)` rounds with `std::round` (half away from zero) → use `f64::round`.
- Clipper offsets use `ClipperOffset` with `jtMiter`/`jtRound` and the arc tolerance
  `CLIPPER_OFFSET_SCALE`-adjusted defaults in ClipperUtils; keep the exact constants.
- Floating point: keep `float` where upstream uses `float` (e.g. layer heights are `coordf_t`
  = double, but `Flow` widths are `float`). Do not "upgrade" precision.
