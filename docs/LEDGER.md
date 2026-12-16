# Port ledger

Status values: `todo`, `partial`, `ported`, `skipped` (out of scope, reason in Notes).
Upstream paths are relative to `third_party/OrcaSlicer/src/libslic3r` unless prefixed
with `deps_src/`. The reference tree is pinned at tag **`v2.3.2`** (commit `c724a3f5f5`),
the same release that produced every ground-truth file in `tests/fixtures`. It was
previously pinned 990 commits earlier at `05533a7fd3` (`2.3.1-beta-2277`); the
file-by-file delta of that bump is `docs/PIN_V232_DELTA.md`.

**This table is the only status record.** It used to be followed by one table per wave,
with a preamble telling the reader that the later section won where they disagreed. They
disagreed often, and several first-table rows still read `todo` for modules that waves 4-9
had fully ported. Wave 10 merged them into the single table below; every row was checked
against the code, not against the wave notes, which were themselves wrong in three places
(see *Corrections made during reconciliation*). The per-wave narrative that did not
duplicate a status row is kept at the bottom as history.

Anything a wave adds goes in this table. Do not start a new one.

## Foundations

| Upstream | Rust | Status | Notes |
|---|---|---|---|
| libslic3r.h, libslic3r.cpp | slic3r-core/src/libslic3r.rs | ported | constants, scaling, error type |
| deps_src/clipper/clipper.{hpp,cpp} | slic3r-clipper | ported | both flavours incl. the Z-payload variant; own test suite |
| deps_src/admesh/* | slic3r-admesh | ported | read/write, connectivity, normals, shared vertices, repair |
| Config.{hpp,cpp} | config.rs, print_config/dynamic.rs | ported | option types, grammars, `ConfigOptionDef`/`ConfigDef` and the substitution structs in `config.rs`; `ConfigBase`, `DynamicConfig`, `DynamicPrintConfig` and the JSON profile loader in `print_config/dynamic.rs`. `apply_only` creates each listed key from this config's own definition *before* looking for it in the source (Config.cpp:461-499); the port had the two steps inverted and skipped a key the source did not have, which is why `full_print_config()` could not carry a key `PrintConfigDef` defines and no static class declares -- twelve footer-parity rows. Not ported there: the `key#index` branch, which assigns one element of a vector option from a key like `wipe_tower_x#2`; no profile this port reads uses that spelling. v2.3.2 delta in: `ConfigOptionDef::min`/`max` are `f32` with `-FLT_MAX`/`FLT_MAX` defaults, not `int`/`INT_MIN`/`INT_MAX` (`dc27345b0`) -- at the old pin every fractional bound `PrintConfig.cpp` wrote truncated to an integer and did nothing, and nine of them bite now; `is_value_valid(value, max_precision = 4)` replaces the open-coded range tests in `validate()`, with NaN valid for a nullable option, negatives rejected against `min == 0` ahead of the tolerance, and a 1e-4 band around either bound; and `operator==` on `ConfigOptionFloat`, `ConfigOptionPercent`, `FloatOrPercent` and the *nullable* float-vector compare uses `is_approx` (`f91971baf`), with the non-nullable vector compare and `operator<` left exact as upstream leaves them. Skipped: `DynamicConfig::diff_report` (a log dump), the `STATIC_PRINT_CONFIG` MSVC workaround, `coPointsGroups`/`ConfigOptionEnumsGenericNullable` in the cereal archive switches |
| PrintConfig.{hpp,cpp}, PrintConfigConstants.hpp | print_config/ | ported | the full FFF option table (627 keys), enums, `handle_legacy`, the static config classes and `validate()`; SLA and CLI-only definition classes skipped. The v2.3.2 delta is in: 18 new keys, each in the static class upstream declares it in -- which includes `set_other_flow_ratios` / `support_flow_ratio` / `support_interface_flow_ratio` moving from `PrintRegionConfig` to `PrintObjectConfig` (`e6b93f9b9`); `FuzzySkinType::DisabledFuzzy`; `SupportMaterialStyle` renumbered (`5c9f6a82f`, inert upstream but it is the integer we store); `BedType`'s key respelled `SuperTack Plate`; `NozzleType::E3D`; new `PowerLossRecoveryMode` and `WipeTowerType`; the `bed_temperature_formula` and `fuzzy_skin` default changes; the `bridge_density` / `fill_multiline` / `wipe_tower_rib_width` / junction-deviation ranges; and `enable_power_loss_recovery`'s bool-to-enum and `machine_switch_extruder_time` -> `machine_tool_change_time` in `handle_legacy`. `printer_agent` is in the def table only, as upstream declares it in no static class. `print_time_sec` / `used_filament_length` belong to `PrintStatisticsConfigDef`, which is not ported. Not ported: `extend_extruder_variant`, `normalize_stride2_floats` and the multi-variant `set_with_restore` rework (`4f8097f7f`), which only the preset/tab path reaches. **98 of the 627 options are read by nothing, 18 of them new with the pin bump — see [OPTIONS.md](OPTIONS.md) and [PIN_V232_DELTA.md](PIN_V232_DELTA.md)** |
| MaterialType.{hpp,cpp} | material_type.rs | ported | the per-filament physical-constant table; only `brim.rs` reads it today |

## 2D geometry

| Upstream | Rust | Status | Notes |
|---|---|---|---|
| Point.{hpp,cpp} | point.rs | ported | |
| Line.{hpp,cpp} | line.rs | ported | |
| MultiPoint.{hpp,cpp} | multipoint.rs | ported | |
| Polygon.{hpp,cpp} | polygon.rs | ported | |
| Polyline.{hpp,cpp} | polyline.rs | ported | with the BBS `fitting_result` side table and its bookkeeping (`reverse`, `clip_end`, `split_at_index`, the two `append` overloads, `simplify_by_fitting_arc`). Until wave 13 this row read `ported` while none of that existed, which is why arc fitting ran at emission |
| ExPolygon.{hpp,cpp} | expolygon.rs | ported | `medial_axis` is live (both overloads) since wave 5; the "stubbed, needs Voronoi" note is retired |
| BoundingBox.{hpp,cpp} | bounding_box.rs | ported | |
| Geometry.{hpp,cpp} | geometry/mod.rs | ported | non-Voronoi helpers, `Transformation`, orientation predicates |
| Geometry/ConvexHull | geometry/convex_hull.rs | ported | monotone chain, all overloads, rotating calipers |
| Geometry/Voronoi, VoronoiUtils | geometry/voronoi.rs | partial | built over the `boostvoronoi` crate; the CGAL-backed repair pass and `VoronoiUtilsCgal` are skipped |
| Geometry/VoronoiOffset | geometry/voronoi_offset.rs | partial | `annotate_inside_outside` and helpers; `offset()` and `skeleton_edges_rough` are unreachable from the FDM path |
| Geometry/MedialAxis | geometry/medial_axis.rs | ported | |
| Geometry/Circle | geometry/circle.rs | ported | `circle_center`, Taubin-Newton, RANSAC, Welzl |
| Geometry/Curves, Bicubic | gcode/seam_placer/curves.rs | partial | `fit_cubic_bspline` + `CubicBSplineKernel`, the parts the seam placer instantiates |
| MutablePolygon.{hpp,cpp} | mutable_polygon.rs | ported | |
| EdgeGrid.{hpp,cpp} | edge_grid.rs | ported | SVG/PNG debug output and the `#if 0` blocks skipped |
| AABBTreeLines.hpp | aabb_tree_lines.rs | ported | the real implicit balanced tree, plus the `AABBTreeIndirect.hpp` entry points it instantiates. Supersedes the linear-scan `LinesDistancer` wave 5 put in the seam placer |
| AABBTreeIndirect.hpp | gcode/seam_placer/aabb_tree.rs | partial | the indexed-*triangle* half: tree build, ray first/all hits, `is_any_triangle_in_radius`. The ray queries are generic over `RayIntersectorType::VectorType::Scalar` upstream and the seam placer passes a `Vec3d` ray over the `float` tree (`SeamPlacer.cpp:180-183, 191-199`, behind its own `FIXME` about the float overload not compiling), so `invdir`, `ray_box_intersect_invdir` and the traversal's `min_t` all run in `f64` against a box cast up from `f32`; they were `f32` here until wave 13 |
| KDTreeIndirect.hpp | gcode/seam_placer/kd_tree.rs, shortest_path.rs | partial | 3D/f32 copy in the seam placer, 2D/f64 copy in `shortest_path.rs` |
| MinimumSpanningTree.{hpp,cpp} | support/minimum_spanning_tree.rs | ported | filed under `support/` because the tree generator is its only consumer |
| MarchingSquares.hpp | fill/marching_squares.rs | ported | |
| ClipperUtils.{hpp,cpp}, ClipperZUtils.hpp | clipper_utils.rs | ported | `union_pt_chained_outside_in` / `order_nodes` on `ShortestPath::chain_clipper_polynodes` (upstream FDM callers: `Brim.cpp`, `FillConcentric.cpp`; `fill/fill_concentric.rs` still uses a private reconstruction that agrees on the corpus). Clipper errors panic rather than return `Result`, as upstream aborts |
| Algorithm/RegionExpansion, LineSplit | algorithm/ | ported | |
| ShortestPath.{hpp,cpp} | shortest_path.rs | ported | also carries private ports of `KDTreeIndirect` and `MutablePriorityQueue` |
| ShortEdgeCollapse | - | skipped | speed-only; `std::shuffle` consumption is unspecified, so upstream itself differs per stdlib. Its one FDM caller, `compute_global_occlusion`, asks for 16000 triangles, and the collapse loop is `while (face_indices.size() > target)`, so on a corpus-sized mesh (M4 is 480 facets) nothing is collapsed. The tail of the function still runs unconditionally and rebuilds `vertices`/`indices`, but it keeps the face order and each face's vertex order, only renumbering vertices into first-use order and dropping unreferenced and degenerate ones -- so for a manifold mesh the triangle areas, the sampler's running sums and the AABB tree are all unchanged and skipping it is observationally equivalent, not merely faster |

## Meshes and slicing

| Upstream | Rust | Status | Notes |
|---|---|---|---|
| TriangleMesh.{hpp,cpp} | triangle_mesh.rs | partial | + `MeshSplitImpl`. Not ported: `its_convex_hull` / `convex_hull_3d` (upstream calls qhull, not vendored), `TriangleMesh::convex_hull` / `its_convex_hull_2d_above`, `horizontal_projection`, the GUI/SLA generators |
| TriangleMeshSlicer.{hpp,cpp} | triangle_mesh_slicer.rs | partial | `slice_mesh` / `slice_mesh_ex` complete, and so is the **slab family**: `slice_mesh_slabs` (`:2058-2158`), `slice_slabs_make_lines` (`:911-975`), `slice_facet_with_slabs` (`:587-906`) and `make_slab_loops` (`:1537-1661`) — about 610 lines at this pin, not the 1 200 an earlier note estimated from stale line numbers. That is what painted support enforcers and blockers were blocked on; `PrintObject::project_and_append_custom_facets` is its only headless caller, from `Support/SupportMaterial.cpp:1332-1333`, `Support/TreeSupport.cpp:973-974` and `Support/TreeSupport3D.cpp:205-206`, and it is now ported and wired, so `format/bbs_3mf.rs` no longer refuses `paint_supports`. Line collection is deterministic, unlike upstream, in the slab path too (per-facet buckets merged in facet order instead of a 64-way mutex array). Still not ported: `project_mesh` (SLA / GUI) and the cut family (`cut_mesh`, `triangulate_slice`, `slice_facet_for_cut_mesh`), which need Tesselate + CGAL. Quirk recorded in the tests: for a volume whose transform has a negative determinant, `mirrored_sign` keeps the face orientation the mesh winding gives it, so the projected loops come out clockwise — upstream's behaviour, carried over unchanged |
| Slicing.{hpp,cpp} | slicing.rs, print_object/slicing_params.rs | ported | `SlicingParameters`, `smooth_height_profile`, `generate_object_layers`; the `ModelObject`/`PrintConfig` entry points landed in `print_object/slicing_params.rs` |
| Model.{hpp,cpp}, ObjectID.hpp | model.rs | ported | ownership downwards by value, `ObjectId` identity preserved, meshes `Arc`-shared. Wave 13 added `FacetsAnnotation` with its hexadecimal 3MF codec (`Model.cpp:3406-3521`), the four painting annotations on `ModelVolume` (so `is_fdm_support_painted` / `is_seam_painted` / `is_mm_painted` / `is_fuzzy_skin_painted` answer from data instead of returning `false`), `Model::{curr_plate_index, plates_custom_gcodes, get_curr_plate_custom_gcodes}`, `ModelInstance::{arrange_order, loaded_id, use_loaded_id_for_label}` + `get_labeled_id`, `En3mfType` and `Model::read_from_archive`'s importer routing, which `pipeline::load_input_model` is now the production caller of. No cut/emboss/SLA/arrange/convex-hull; bounding-box caches dropped |
| Format/STL, Format/OBJ+objparser | format/stl.rs, format/obj.rs | ported | |
| Format/3mf | format/threemf.rs | partial | read-only: container, model XML, per-object/volume config, layer-height profile. No writing, painting data, SLA points or thumbnails. Reached **only** for a file `check_3mf_from_prusa` recognises — 2 of 457 real archives surveyed, the other 2 PrusaSlicer-family ones being SuperSlicer, which upstream's probe does not recognise (`docs/PROJECT_3MF.md`). It is reached *at all* only since `pipeline::load_input_model` started routing a `.3mf` through `Model::read_from_archive`; before that it was dead in production and baselined in `tools/coverage_diff_baseline.json`, and `tools/coverage_corpus.json`'s `model_3mf_prusa` case is what keeps it alive. Its entry loop now skips a traversing or absolute entry name, which upstream has only in `bbs_3mf.cpp`. Wave 13 fixed a silent drop: a `<volume>`'s `matrix` metadata was parsed with the 12-number column-major `transform`-attribute reader, where `3mf.cpp:2096` uses `Geometry::transform3d_from_string` (`Geometry.cpp:731`), 16 numbers row-major — the mismatch returned the identity, so every PrusaSlicer-family per-volume matrix was lost. The round-trip fixture carried a 12-number string, which is why it passed. `has_transform` now uses Eigen's relative `isApprox` on the 4x4, as `3mf.cpp:2097` does, instead of an element-wise comparison |
| Format/bbs_3mf | format/bbs_3mf.rs | partial | read-only, and **this is the importer OrcaSlicer uses for its own files** (`Model.cpp:385-396`), which `pipeline::load_input_model` now takes for every `.3mf` input. Relationship files, the `3D/Objects/*.model` indirection with `(path, id)` object keys, `model_settings.config`'s per-object / per-part settings, `subtype`, volume matrix, `source_*` and `mesh_stat`, the plates and their instance maps, `project_settings.config` as JSON, `custom_gcode_per_layer.xml` (the live per-layer chain — `3mf.cpp`'s is commented out upstream), `layer_heights_profile.txt`, `layer_config_ranges.xml`, and all four paint attributes. No writing, no backup/restore, no embedded presets, no thumbnails / `Auxiliaries/` / `slice_info.config` / `cut_information.xml` / `brim_ear_points.txt` / `<assemble>` / text + emboss configurations, no `mesh_shared` mesh sharing. Before wave 13 every OrcaSlicer project failed to load outright |
| — (no upstream counterpart) | format/archive.rs | ported | **Not a port.** The zip hardening both 3MF readers open their container through, because this engine is a separate process fed files by strangers and upstream bounds nothing: `3mf.cpp` and `bbs_3mf.cpp` hand every entry to miniz and read what comes back. Caps the entry count (4096), the uncompressed bytes one entry may produce (1 GiB) and the bytes one archive may produce in total (2 GiB) — 19x / 2.4x / 2.4x the largest of the 457 real archives surveyed in `docs/PROJECT_3MF.md`, which is where the numbers come from — checking the declared sizes up front and the produced bytes while reading, since a zip's declared sizes are the attacker's to choose. Refuses a traversing or absolute entry name: upstream's four shapes (`/../`, leading `../`, trailing `/..`, bare `..`) come from `bbs_3mf.cpp`'s classification loop, which `3mf.cpp` has no equivalent of. Clamps the read buffer, which both readers used to size from the declared uncompressed size, so a 200-byte archive declaring 4 GB asked the allocator for 4 GB and an allocation failure aborts the process |
| TriangleSelector.{hpp,cpp} | triangle_selector.rs | partial | the decode half only: `TriangleSplittingData`, `deserialize` (with `perform_split`, `child_neighbors`, `triangle_midpoint`, `neighbor_child` and the midpoint allocator), `get_facets`, `get_facets_strict`, `has_facets`, `num_facets`. Every editing entry point, the whole `Cursor` hierarchy, `serialize`, seed/bucket fill, `garbage_collect` and `remap_triangle_state` are GUI-only (rule 5) |

| Preset.cpp, PresetBundle.cpp (option lists only) | print_config/preset_options.rs | partial | `s_Preset_print_options` (330), `s_Preset_filament_options` (118), `s_Preset_machine_limits_options` (21), `s_Preset_printer_options` (106), `Preset::printer_options()`'s three-way concatenation and `PresetBundle.cpp`'s `s_project_options` (13), all verbatim and in upstream order. `DynamicPrintConfig::full_fff_config` applies them at their definition defaults, which is `PresetBundle::full_fff_config()`'s key set and therefore the footer's; it also carries "set all the nullable values to nils" (PresetBundle.cpp:262-272), without which five of the sixteen `filament_*` extruder overrides print into the footer where the oracle omits them. Everything else in those two files stays out of scope per [PORT_PLAN.md](PORT_PLAN.md): preset collections, inheritance, vendor bundles, the wizard, dirty-option tracking, `PhysicalPrinter`, the SLA lists. **Note the two upstream config assemblies disagree:** the GUI hands `Print::apply` `PresetBundle::full_config()`, whose keys are that union, while the CLI starts from an *empty* `m_print_config` and squares it with a static `FullPrintConfig` (OrcaSlicer.cpp:3524-3537). The 56 ground-truth files were sliced in the GUI from imported `.orca_printer` bundles, so the GUI assembly is the one to match |

## Print pipeline

| Upstream | Rust | Status | Notes |
|---|---|---|---|
| PrintBase.{hpp,cpp} | print/base.rs | ported | `PrintState`/`SlicingStatus`/`PrintController`; state mutex dropped (single-threaded driver) |
| PrintApply.cpp | print/apply.rs | partial | ref-counted `PrintObjectRegions` became an index into `Print::shared_regions` plus a sweep; painting regions unreachable. `compute_filament_override_value` is ported: the sixteen `filament_*` retract overrides reach the printer's retract settings (see [OPTIONS.md](OPTIONS.md)). The extruder-variant resolution (`update_values_to_printer_extruders{,_for_multiple_filaments}`, in print_config/dynamic.rs) is ported: a P1S's Standard/High Flow vectors shrink to the fitted hotend's entries. BBS `filament_map` auto-mapping (`m_ori_full_print_config`) / plate diffs skipped. v2.3.2's `b37f68d77` guards the three `cfg.fuzzy_skin = All` promotion sites on `!= DisabledFuzzy`, which is the whole of what `fuzzy_skin`'s new `disabled_fuzzy` default does; painted regions are unreachable here so there is nothing to guard yet, and the module doc says to carry that change when they become reachable |
| Print.{hpp,cpp} | print/{mod,process,validate,wipe_tower}.rs | partial | steps, extruders, geometry, `validate()` (error strings verbatim), the `process()` driver, `_make_skirt` and `_make_brim`. `psWipeTower` is real: it builds `m_tool_ordering` on every by-layer print (and fails an empty one), and `_make_wipe_tower` runs both branches (BBL `WipeTower`, Prusa `WipeTower2`) into `WipeTowerData`; `has_wipe_tower`, `first_layer_wipe_tower_corners` (skirt and first-layer hull) and the BBL purge (`bbl_purge_length`, from GCode.cpp:846) are ported, and the exporter splices `WipeTowerData` into the file; `is_BBL_printer` is set by the pipeline from `printer_model`, as upstream's CLI does. Still missing: `FakeWipeTower`, the construct_mesh meshes, `wipe_tower_data(filaments_cnt)`'s pre-slice estimate, the tower collision warnings of `layered_print_cleareance_valid`, the first-layer-islands fallback of `finalize_first_layer_convex_hull`, `ConflictChecker` and `SkirtType::PerObject` |
| PrintRegion.cpp | print_region.rs | ported | `config_hash` hashes serialised values; only a pre-filter before full comparison |
| PrintObject.cpp | print_object/ | partial | every `posPrepareInfill` pass is live, `bridge_over_infill` included (`shells.rs`), and `estimate_curled_extrusions` runs on `support_spots_generator`. `posDetectOverhangsForLift`: the step body, `get_certain_layers`, `Print::layers_sorted_for_object` and `GCode::needs_retraction`'s `is_through_overhang` are ported in `print_object/overhangs_for_lift.rs`; the call from `print/process.rs` and the lift-type choice in `gcode/export.rs` are not wired yet (patch owed to those files' owner). **`print_object/mod.rs`'s own header table still describes `bridge_over_infill`, `posSupportMaterial` and `posEstimateCurledExtrusions` as stubs; that table is stale, this row is not** |
| PrintObjectSlice.cpp | print_object/slice.rs | partial | mm-segmentation unreachable (painting not ported); `transform_hole_to_polyholes` is live since wave 10; BBS conical overhang skipped |
| Layer.{hpp,cpp} | layer.rs | ported | `make_perimeters`, `make_fills` and `make_ironing` drive their generators; the `simplify_*` passes (walls, infill, `SupportLayer::simplify_support_extrusion_path`) run the arc fitter. The earlier claim that the simplify passes drove anything was false until wave 13: they were empty `TODO(arc-fitting wave)` stubs |
| LayerRegion.cpp | layer_region.rs | ported | `process_external_surfaces` on `bridge_detector`, `make_perimeters` on the perimeter generator, `simplify_{entity_collection,path,multi_path,loop}` (shared with `Layer::simplify_support_*`) on the arc fitter |
| BridgeDetector.{hpp,cpp} | bridge_detector.rs | ported | Its only reachable caller is `PerimeterGenerator::process_no_bridge` (`counterbore_hole_bridging != None`, off by default). Upstream's other construction, `LayerRegion.cpp:793`, sits in the disabled `#else` half of `process_external_surfaces`; the live `#if 1` half uses the free `detect_bridging_direction`, which `layer_region.rs` calls. So bridge *angles* never depended on this struct |
| Flow.{hpp,cpp} | flow.rs | ported | `support_material_flow()`, `support_material_interface_flow()`, `support_material_1st_layer_flow()` and `support_transition_flow()` (Flow.cpp:214-253) live here; they had been ported inside `support/support_parameters.rs` (still re-exported from there), and `SupportParameters` has always built its flows through them, so the earlier "computes its own widths" note was stale and moving them changed no corpus number. Their nozzle lookup is `print_region::nozzle_diameter_at`, which now follows `get_at`'s front-element fallback (Config.hpp:613); it used to clamp to the last element, which differed on printers with mixed nozzle diameters |
| Surface, SurfaceCollection | surface.rs, surface_collection.rs | ported | SVG helpers skipped |
| ElephantFootCompensation | elephant_foot_compensation.rs | ported | `contour_distance` skipped (superseded upstream, uncalled) |
| Brim.{hpp,cpp} | brim.rs | partial | `make_brim` and the ear/infill variants, on `material_type.rs`; painted ears not ported. v2.3.2's `3dc80593b` is in (`docs/PIN_V232_DELTA.md` item 4): `use_brim_efc_outline`'s four-way gate and the one call site that reaches this port, `outer_inner_brim_area`'s base slices, per-volume-group slices and `objectIsland`. Its 1145-line diff is 992 deletions of the PrusaSlicer-derived brim Orca no longer calls, which this port never had except for `max_brim_width` and `get_print_bottom_layers_expolygons`, both now deleted here too; the default path is byte-identical. Not ported with it: `make_brim_ears`'s snapping of painted ears to the compensated outline, and therefore the three geometry helpers that exist only to serve it (`closest_point_on_expolygons`, `find_containing_expolygon_index`, `closest_point_on_matching_island`), plus `make_brim`'s bounding-box loop, which is not ported either |

## Perimeters and infill

| Upstream | Rust | Status | Notes |
|---|---|---|---|
| PerimeterGenerator | perimeter_generator/mod.rs | ported | `process_classic` + `process_arachne`. Thin walls and gap fill emit real extrusions since `medial_axis` landed. `process_no_bridge` fully ported, `BridgeDetector` and all. `extra_perimeters_on_overhangs` (opt-in) now runs upstream's `detect_bridging_direction` skip test; before that it smothered a bridgeable span in overhang perimeters and emitted no bridge at all |
| Feature/FuzzySkin, libnoise 1.0 (Perlin, Billow, RidgedMulti, Voronoi and the noisegen they use) | perimeter_generator/fuzzy_skin.rs, perimeter_generator/libnoise.rs | ported | all five noise types. libnoise is not vendored upstream (`deps/libnoise` fetches it); ported from the pinned, hash-checked archive, LGPL-2.1+. Its modules use seed 0, so their displacements are deterministic and match OrcaSlicer 2.3.2 point for point (`tests/fixtures/fuzzy_skin`, 99%+ within 2 um); the point spacing stays random upstream. **Deliberate divergence:** the random stream is deterministic, seeded per fuzzed run from the config, slice Z and the run's own geometry, where upstream seeds `mt19937` from `std::random_device`. Upstream is unreproducible here, so there is no oracle to lose, and a quoting engine must not return different filament totals for the same file. See `NoiseModule` |
| VariableWidth.{hpp,cpp} | fill/variable_width.rs + perimeter_generator/mod.rs | partial | split across its two callers until a crate-root module exists |
| Arachne/* | arachne/ | ported | utils, all 7 beading strategies, `SkeletalTrapezoidation`, `WallToolPaths`; arena + intrusive list instead of `std::list` and raw pointers |
| ExtrusionEntity.{hpp,cpp} | extrusion_entity.rs | ported | `ExtrusionLoopSloped` (scarf seam) landed in wave 9 |
| ExtrusionEntityCollection.{hpp,cpp} | extrusion_entity_collection.rs | ported | `chained_path_from` really reorders since `ShortestPath` landed |
| ExtrusionRole.hpp | extrusion_role.rs | ported | the `;TYPE:` strings are preserved verbatim |
| Fill/* | fill/ | partial | the driver and all 26 patterns, `FillAdaptive` + its octree, `Lightning/*` and `split_solid_surface` included. `Fill::_create_gap_fill` is ported (it was a documented no-op until `medial_axis` and `variable_width` landed, then stayed one); so is `variable_width` on the Arachne branch of `fill_surface_extrusion`, which had been falling back to the thick polylines' centre lines. `Fill::connect_base_support` and its helpers (`mark_boundary_segments_overlapping_infill`, `base_support_extend_infill_lines`, `emit_loops_in_band`, `evaluate_support_arches`) are ported; they were a stub falling back to `chain_polylines` and were the whole of `docs/ACCURACY.md` finding 3, -6 393 mm on `M2-P5` and -4 290 mm on `M3-P5`. Both cases pass now and nothing else in the corpus moved. The +1.7% / +3.8% base-support residual that followed was not in this module: `SupportGridPattern` had the `EdgeGrid` backend where upstream `#define`s `SUPPORT_USE_AGG_RASTERIZER` (see the Support row); with the AGG backend, support base and interface match the oracle to 0.01 mm on both cases. `FillLockedZag::fill_surface_extrusion` / `fill_surface_locked_zag` are ported (FillRectilinear.cpp:3491-3605); before, `LockRegionParam` was read by nothing and `skin_infill_density`, `skeleton_infill_density`, `skin_infill_depth`, `infill_lock_depth`, `skin_infill_line_width` and `skeleton_infill_line_width` changed nothing (the audit called them consumed because `print_config/statics.rs` names them). Oracle-checked with `tools/orca_oracle.py` on the M1 cube, default and non-default lock options: sparse infill identical segment for segment; reachability row `infill_locked_zag_lock_params`. `group_fills` keeps the lock lists in `std::map` key order (ascending density, ascending `Flow::mm3_per_mm`). The rotation-template metalanguage is ported (`calculate_infill_rotation_angle_for_object`, Fill.cpp:52-217) and wired through `ObjectFillData::rotation_template`; the evaluator is pinned layer by layer against two OrcaSlicer 2.3.2 oracles, and a real slice with each template reproduces the oracle's sparse infill segment for segment (reachability row `infill_rotate_template_metalanguage`). Deviation: the `B` / `T` shell counts come from the object's first region, as `ObjectStepContext` has no `Print::default_region_config()`. The fill density is `float(0.01 * density)` taken in double as upstream (`fill_density_from_percent`); the `f32` product it replaced put `M1-P18`'s crosshatch transitions on the wrong layers (+10.4% extruding moves, now -1.0%). `connect_infill` sorts its arches with `algorithm::msvc_sort` (MSVC STL introsort) so equal-length arcs tie as in the Windows build, and `FillCrossHatch` rounds its pattern points as `Point(double)` does; `M1-P18` sparse infill now matches OrcaSlicer 2.3.2 segment for segment (10 582 moves, 363 arcs). `determine_bridging_angle`'s fixed CrossHatch / 3D-honeycomb angle is gone, as v2.3.2 comments it out (PrintObject.cpp:2617-2628, `f27605eac`): `M1-P18`'s one internal bridge at z = 19.2 came out at 90 degrees where the oracle lays 7.1 degrees, and with the branch deleted the bridge reproduces the oracle (752.30 mm against 736.76 mm, net E identical). `infill_direction` is dead in that function now; `dominant_pattern` is still read by the Hilbert / Octagram offsets at its tail. Pinned by `internal_bridge_angle_is_never_fixed_by_pattern` |
| Fill/FillLateralLattice | fill/fill_rectilinear.rs | ported | **upstream defect, reproduced:** `lateral_lattice_angle_1 == lateral_lattice_angle_2` makes the two sweeps coincide, and `take_polyline`'s `debug_assert!(idx_start != idx_end)` (`FillBase.cpp:532`) fires. Both are independent user settings over the same `-75..75` range, so a user can reach it; in release it means doubled-up coincident extrusions. Left faithful |

## Support

| Upstream | Rust | Status | Notes |
|---|---|---|---|
| Support/SupportLayer, SupportParameters, SupportCommon, SupportMaterial | support/ | ported | classic grid and snug generators; debug SVG skipped. `SupportGridPattern` uses the AGG rasterizer backend (`rasterize_polygons`, `contours_simplified`, `dilate_trimming_region`, `seed_fill_block`, and the AGG 2.4 scanline rasterizer they drive in `support/agg_rasterizer.rs`), because SupportMaterial.cpp:21 `#define`s `SUPPORT_USE_AGG_RASTERIZER`; the `#else` `EdgeGrid` backend it had before put island outlines 16 nm off upstream's, which cost one rung per island per layer and was the whole +456.96 mm (`M2-P5`) / +581.08 mm (`M3-P5`) base-support residual. The support *areas* are the oracle's: the first support layer, the one filled with `ipRectilinear` rather than `ipSupportBase`, reproduces `M2-P5` and `M3-P5` segment for segment (170 / 191 undirected segments, 1 753.661 / 1 045.877 mm, identical to three decimals). Every later layer goes through `Fill::connect_base_support` (see the `Fill/*` row), which is ported now; both support cases pass |
| Support/TreeSupportCommon, TreeModelVolumes | support/ | ported | the tree prerequisites |
| Support/TreeSupport3D | support/tree_support_3d.rs | ported | the organic style, driven from `Print::object_generate_support_material` |
| Support/TreeSupport | support/tree_support.rs | ported | the BBS `TreeSlim` / `TreeStrong` / `TreeHybrid` styles and the sharp-tail / cantilever detection. **Wave 4's "still todo, yields no support" note is stale**. Wave 13 closed the last painting gap: `m_vertical_enforcer_points` is carried on `SupportObjectView` and both consumers are ported — the per-layer contact points of `generate_contact_points` (`:3208-3221`, `:3336-3342`) with the radius-0 / faked-`is_sharp_tail` / `skin_direction` quirks the call site's defaulted arguments produce, and the 0.5 mm circles the organic path appends (`TreeSupport3D.cpp:3405-3419`), 315-segment because `make_circle` is handed `SUPPORT_TREE_CIRCLE_RESOLUTION` as its *error* in scaled units |
| Support/SupportSpotsGenerator | support/support_spots_generator.rs | ported | everything upstream still compiles: `Params`, `ExtrusionLine`, `get_flow_width`, `estimate_curled_up_height`, `estimate_malformations`. The stability estimator the file is named after is inside a `/* ... */` block upstream and does not exist at this pin |

## G-code

| Upstream | Rust | Status | Notes |
|---|---|---|---|
| GCodeWriter.{hpp,cpp} | gcode/gcode_writer.rs | ported | `emit_axis` transcribed literally; formatting quirks pinned. v2.3.2 (`docs/PIN_V232_DELTA.md` item 2) added: the spiral Z-hop's linearisation when `enable_arc_fitting` is off (`f9d551929`), whose segment count scales from `resolution` and whose coordinates carry `ostream`'s six significant digits rather than the three-decimal quantisation of every other motion line; `eager_lift` (`21399999f`), which centres the spiral a radius to the right instead of perpendicular to the next travel; `enable_power_loss_recovery` (`7c91459c3`, `5c547ea4a`); `set_extruders`' reset of the current extruder; and `G17`'s comment. Deliberately *not* renamed: `lift` is upstream's `lazy_lift`, kept because `print/apply.rs`'s tests call it, and `LiftType::LazyLift` is upstream's `SlopeLift` |
| Extruder.{hpp,cpp} | gcode/extruder.rs | ported | |
| GCode.{hpp,cpp} | gcode/export.rs, gcode/wipe.rs | partial | the driver emits G-code, with arc fitting (reading the table the simplify step stores; skirt and brim are never simplified, so never fitted, as upstream), the avoid-crossing detour, the scarf seam and the spiral-vase filter all live. Wave 13 added the per-role flow ratios and jerks, the resonance clamp, the adaptive volumetric speed, small perimeters, `wipe_before_external_loop`, the `m_skirt_done` skirt ladder (`skirt_height`, draft shield, `single_loop_draft_shield`, `skirt_start_angle`) and the `printer_structure` timelapse retraction. The wipe tower is in: `WipeTowerIntegration` (gcode/export/wipe_tower_integration.rs), `set_extruder`'s multi-extruder branch and a per-extruder `process_layer` (wiping extrusions first); a two-filament P1S export matches the OrcaSlicer 2.3.2 oracle's 4375 tower lines, 100 filament changes, filament per extruder within 0.03% and model time within 0.06%, the Ender-3 S1 (`WipeTower2`) one within 0.05% and 0.09%. The initial-filament block runs for Bambu Lab printers only, from 2.3.2 (664a34f12/c2c796ef2). Since then `process_layer` also groups by `lslices` island and lays support first (7b53f77), and the priming-overlap check, `enable_wrapping_detection`, the nozzle-change branch and the two-nozzle timelapse stop are in (2d0885c). The `CONFIG_BLOCK` footer is upstream's: OrcaSlicer's banned keys rather than PrusaSlicer's, all-nil nullable options skipped, `extruder_colour` written with `filament_colour`'s value, `wipe_tower_x`/`wipe_tower_y` written twice (2b5ed29), and the four `first_layer_*` / `bed_shape` trailer lines `_do_export` appends after it (b3478a3); `tools/footer_parity.py --check` has no exporter class left. Not ported there: the per-object brim order and tower-relative instance chaining. The per-layer custom-G-code chain is closed end to end: the reader is `format/bbs_3mf.rs`'s `extract_custom_gcode_per_print_z_from_archive`, `model.rs` carries `plates_custom_gcodes` / `curr_plate_index` / `get_curr_plate_custom_gcodes`, `print/apply.rs` carries the plate's list onto the `Print` on a re-apply, `ToolOrdering::assign_custom_gcodes` tags each `LayerTools`, and `ProcessLayer::emit_custom_gcode_per_print_z` emits the `Pause_Print` / `Custom_Code` tag and the event's text (GCode.cpp:4036-4120, most of which is `#if 0`: BBS removed the colour-change emission, so every type but `PausePrint` takes the `Custom_Code` arm). The `M73 C*` lines around those tags are `GCodeProcessor`'s post-process pass, which is now ported (see the `GCodeProcessor` row); the P1S cube with a pause at z=2.2 gets five of them, `C7 C6 C2 C1 C0`, gapped because the start G-code's long waits leave few timed moves between them. `file_start_gcode` is in: `export_to_string` renders it ahead of `; generated by` (GCode.cpp:2482-2493) with `print_time_sec` / `used_filament_length` bound to the two `ETags` v2.3.2 added (`@PRINT_TIME_SEC@`, `@USED_FILAMENT_LENGTH@`), and both `do_export` and `pipeline::slice_to_gcode` now replay, run `GCodeProcessor::run_post_process` and *then* write, which is upstream's order (GCode.cpp:2136, then `BackgroundSlicingProcess`); the CLI used to write its file before the replay, so its output carried both tags verbatim. The placeholder lines are also emitted in the shape the processor can read -- `;<tag>` with no space and nothing appended -- and gated by printer kind (GCode.cpp:2506, 3431), with the first/last `M73` placeholders at GCode.cpp:2629 and 3418 and the footer completed with `; filament cost` / `; total filament used [g]` / `; total filament cost`; on M1-F1 all 180 of the oracle's `M73` lines now match in order (was 102) and on M1-P4 119 of 124 (was 0). The timelapse stop now carries its template text, at both the BBL site and the `!is_BBL_Printer()` one (GCode.cpp:4450-4458) that was missing, and `;_SET_FAN_SPEED_CHANGING_LAYER` (GCode.cpp:4472) goes out after `layer_change_gcode`, which is also now given `most_used_physical_extruder_id` and -- faithfully -- *not* `max_layer_z`; see the `TimelapsePosPicker` row for why the picker is still out. The whole `!first_layer && !m_second_layer_things_done` block is in (GCode.cpp:4562-4608): `scan_first_layer`'s `M976 S1 P1` / `M400 P100` inspection pass behind a retraction, the `default_acceleration` / `default_jerk` reset after the initial-layer overrides, the per-extruder `nozzle_temperature` vs `nozzle_temperature_initial_layer` transition and the `bed_temperature_formula` bed reset, each checked line-for-line against `tools/orca_oracle.py` on a profile that makes it fire. It needed `_print_first_layer_bed_temperature` (GCode.cpp:3887-3913) and `custom_gcode_sets_temperature` (GCode.cpp:515-575) with it, because that function primes the writer's cached bed temperature even when the start template is what writes the `M140` -- without the priming the layer-2 reset emits a redundant `M140` the oracle does not have. Its sibling `_print_first_layer_extruder_temperatures` (GCode.cpp:3920-3952) is in at both call sites (GCode.cpp:3044 with `wait = false`, and the BBL-only GCode.cpp:3098-3100 with `wait = true`); its priming arm is inert here (this port's `GCodeWriter::set_temperature` has no cache) but its other arm emits the first layer's `M104`/`M109` for a profile whose `machine_start_gcode` does not set one, which an `orca_oracle` probe with `machine_start_gcode = "G28 ; home"` confirms byte for byte. `travel_to` also now has the short-hop-onto-an-outer-wall branch (GCode.cpp:7042-7058) that takes the wall's acceleration and jerk instead of the travel ones: without it the `M204` landed on the wrong side of the hop on every case, and on a probe profile with `default_acceleration = 6000` it emitted 427 `M204 S10000` against the oracle's 329. Still TODO in-file: thumbnails, adaptive PA, `GCode.cpp:6634`'s second sloped-emission site, `insert_timelapse_gcode`'s `M624`/`M625` label-id wrapper, the per-object skirt, the three fixed-speed `SmallAreaInfillFlowCompensator` call sites inside the arc-emission block. Every non-perimeter loop (skirt, brim, gap fill) is now split nearest the nozzle, `loop.split_at(last_pos)`, as upstream; on the M4 cylinder that starts the port's gap fill -- a closed `ExtrusionLoop` -- at the nozzle, where the oracle's gap fill ends 0.04 mm short of its start and is therefore emitted as open paths from a far end: a `variable_width` closure difference in the fill code, not an exporter one. `print_sequence = by object` is validated and then printed by layer: `_do_export`'s by-object branch is not ported, and `tools/option_audit.py` cannot see it because `print/validate.rs` names the key. `print_object_instances_ordering` is still the `PrintObject` list order rather than `sort_object_instances_by_model_order`, and that is now a deliberate choice rather than a missing field: `ModelInstance::arrange_order` exists, but nothing in this port *writes* it (its only `init_order = true` caller is `Print.cpp:934`'s `layered_print_cleareance_valid`, unported because it needs qhull), and with every key equal upstream's `std::lower_bound` pass is degenerate -- it returns `begin` for every probe, so a faithful read-only port would collapse a multi-instance ordering to one instance. See `docs/PIN_V232_DELTA.md`'s recommended-order list. For the options the exporter still ignores see [OPTIONS.md](OPTIONS.md) |
| GCode/ExtrusionProcessor | gcode/extrusion_processor.rs | ported | `estimate_points_properties` and the variable-speed overhang pass |
| GCode/SmallAreaInfillFlowCompensator, deps_src/spline/spline.h | gcode/small_area_infill_flow_compensator.rs | ported | the model parser and its validation, `modify_flow`, and the default (natural, `cspline`) configuration of `tk::spline` with its band-matrix LU solve; the other spline types, boundary conditions, `make_monotonic`, `deriv` and `solve` are unreachable from it and skipped. A model of fewer than two points is refused rather than reproducing upstream's out-of-bounds read |
| ArcFitter.{hpp,cpp}, the arc half of Circle | gcode/arc_fitter/ | ported | runs where upstream runs it: `PrintObject::simplify_extrusion_path` fits each wall/infill/support path and stores the result on `Polyline::fitting_result`; the seam split and seam-gap clip carry it; `GCode::_extrude` only reads it. Corpus: 101 819 extruding `G2`/`G3` against the oracle's 101 333, `M7-P1` outer wall 741 arcs as the oracle. Before wave 13 the fit ran at emission, after the seam rotation. See ACCURACY.md finding 4 |
| GCode/CoolingBuffer | gcode/cooling_buffer.rs | ported | wired into `GCodeGenerator::post_process_layer`, and not optional there: it is the stage that consumes the `;_EXTRUDE_SET_SPEED` / `;_EXTRUDE_END` markers. It is also where OrcaSlicer's output loses its redundant `F` words (`rewrite_motion_line`): the writer always emits one, and this stage takes it back out when it repeats the value the layer is already running at, which is why the ground truth has bare `G1 X.. Y..` travels and bare `G1 Z..` lifts. Porting that closed the gap between our command-shape histogram and the oracle's to at most one line per shape class on every corpus case |
| GCode/SpiralVase | gcode/spiral_vase.rs | ported | **now wired**: `export.rs` constructs it when `spiral_mode` is set and computes the per-layer `spiral_vase_enable`. Waves 4 and 7 recorded it as ported-but-unwired and blamed the M8-P10 layer-count miss on it; that note is retired |
| GCode/SeamPlacer | gcode/seam_placer/ | ported | all five seam modes incl. the raycast visibility model, alignment strings and B-spline smoothing. Mesh decimation skipped (see `ShortEdgeCollapse`: observationally equivalent at corpus mesh sizes). Seam painting is live, not inert: `gather_enforcers_blockers` reads `ModelVolume::seam_facets`, which `format/bbs_3mf.rs` fills from a project's `paint_seam` and `triangle_selector.rs` decodes; the earlier "`FacetsAnnotation` is not in `model.rs`" note is retired. **On a rotationally symmetric part the aligned seam is chaotic and cannot be chased against the corpus.** Visibility there is Monte-Carlo noise over a flat field (30000 mesh samples, 25 rays each) with an amplitude of about 0.08, `align_seam_points` freezes its global argmin over every candidate of every layer, and every layer then follows that one column -- so the seam angle is decided by which noise sample happened to be lowest. Measured on M4-P4 with the installed OrcaSlicer 2.3.2: rotating the model by 1.5e-5 degrees moves *the oracle's own* print time from 20m17s to 18m09s, and by 8.5e-5 degrees to 21m58s, against the corpus capture's 21m31s; our 1320 s sits inside that band but does not track it. The corpus file's time is one draw, reproducible only from the exact object transform the GUI held, which the harness does not have (it bakes the rotation into the STL in `float`, where the GUI keeps the STL and applies `trafo_centered()` in `double` inside `its_transform`). M4-P1/P3/P5, same mesh and same visibility field at different wall radii, match the oracle's seam coordinates exactly |
| GCode/AvoidCrossingPerimeters | gcode/avoid_crossing_perimeters.rs | ported | debug SVG and the dead `#if 0` half skipped |
| GCode/RetractWhenCrossingPerimeters | gcode/retract_when_crossing_perimeters.rs | ported | `reduce_infill_retraction`'s one consumer, read by `needs_retraction`. The AABB tree over the internal islands is a linear scan behind the same bounding-box test: the predicate is a disjunction, so the answer is identical. Retract count against the oracle went from a median +42.5% to +0.0% across the 56-case corpus |
| GCode/PressureEqualizer | gcode/pressure_equalizer.rs | ported | live in the export chain |
| GCode/FanMover | gcode/fan_mover.rs | ported | live in the export chain |
| GCode/PostProcessor | gcode/post_processor.rs | partial | POSIX only; script execution gated behind an explicit opt-in, default off |
| GCode/ToolOrdering, ToolOrderUtils | gcode/tool_ordering.rs, tool_order_utils.rs | partial | wired: `Print::process` caches it, `_make_wipe_tower` drives it, and the exporter prints from that cached copy (`cal_non_support_filaments` ported for it), applying `WipingExtrusions`' per-copy overrides. `WipingExtrusions` (keyed by `EntityKey`), `generate_first_layer_tool_order`, the BBL flush-matrix / keep-sequence branches, the raft-gap tower layer and `get_next_extruder` are ported. Skipped: the dual-nozzle filament-grouping solvers, `check_filament_printable_after_group`, the GUI change statistics; `object_first_layer_wall_extruders` is exposed on the ordering, not written to `PrintObject` |
| GCode/WipeTower* | gcode/wipe_tower.rs, gcode/wipe_tower2.rs | ported | BBL `WipeTower` (`generate_new` block generator, gap/rib walls, final purge) and Prusa `WipeTower2` (priming, ramming, cooling, cone/rib walls) both match OrcaSlicer 2.3.2 oracles tower-line for tower-line (`tests/fixtures/wipe_tower`, generated by `tools/orca_oracle.py`). Skipped: the unreachable legacy BBL generator (`generate`/`plan_tower`/`finish_layer`), preview meshes. Reachable: the exporter half is `gcode/export/wipe_tower_integration.rs`, reachability rows `wipe_tower_bbl` / `wipe_tower2_semm`, and the full exported files match the oracles (`print::wipe_tower_tests::the_*_cli_export_matches_the_orca_oracle`), now including `single_extruder_multi_material_priming`, the only case that reaches `WipeTower2::prime`. `FlushVolCalculator` / `FlushVolPredictor` are ported too (`flush_vol_calc.rs`, d6097e7) and reproduce the matrix the CLI derives from the filament colours, but nothing calls `calc_flush_volumes_matrix` yet: the multi-filament tests still override `flush_volumes_matrix` by hand, and the priming case has to give it *raw* because `prime` purges unmultiplied while a tool change multiplies by `flush_multiplier` (Print.cpp:3320-3335 against 3363-3364) |
| GCode/GCodeProcessor | gcode/gcode_processor/ | ported | time + filament statistics; validated on 56 Orca fixtures. `process_G2_G3` follows v2.3.2 and discretises every arc into `G1` segments (`plan_arc()` for `gcfMarlinFirmware`, `mc_arc()` via `ArcWelder::arc_discretization_steps` otherwise), so `process_G1` carries the axes-based overload and the `G1DiscretizationOrigin` that go with it; measured on OrcaSlicer's own G-code with `tests/acceptance/time_split.py`, the estimator reads their files to a median +0.04% (51 BBL cases) and -0.02% (5 Creality cases). `arc_center` / `arc_discretization_steps` sit in `gcode_processor/arc.rs` pending a `geometry/arc_welder.rs`. `run_post_process` is ported in `gcode_processor/post_process.rs`: `ExportLines` (the `BySize` write-behind cache, `lines_ends` and `synchronize_moves`), `process_placeholders`, `process_used_filament` and `process_line_move`'s `M73 P`/`M73 C` insertion. Not ported there: `process_line_T` and `ExportLines::insert_lines`, the `M104` preheat backtracing, which `result.backtrace_enabled` gates off for every corpus profile (the pass records a file that would need it); and upstream's `format_line_exhaust_fan_control` and `total_g_wipe_tower`, both declared in `run_post_process` and never used in v2.3.2, so the "exhaust-fan lines" are not in upstream's output either. Not ported, all GUI-only: `actual_speed_moves` and the `internal_only` move flag; the arc fields v2.3.2 dropped from `MoveVertex` (`move_path_type`, `arc_center_position`, `interpolation_points`) are still declared here but never set |
| GCodeReader.{hpp,cpp} | gcode/gcode_reader.rs | ported | line lexer, axis accessors, buffer/file parsing |
| CustomGCode.{hpp,cpp} | gcode/custom_gcode.rs | ported | |
| PlaceholderParser.{hpp,cpp} | placeholder_parser.rs | ported | Spirit grammar as recursive descent, own regex subset and MT19937 |
| TriangleSetSampling | gcode/seam_placer/sampling.rs | ported | `area_sum += triangles_area[t_idx]` has a `float` left-hand side and a `double` right-hand side, so the sum is formed in `double` and rounded to `float` once; wave 13 spelled it that way to match, but it is provably the same value as adding in `float` -- `area` is `0.5 *` a `float` and halving is exact, so the addend is a `float`, and the `double` sum of two `float`s is exact, so rounding it once *is* correctly-rounded `float` addition. No behaviour change, and none was expected once the argument was written down. `std::uniform_real_distribution` follows libstdc++, which for `mt19937_64` and a 53-bit mantissa is one draw over 2^64 -- the same reduction MSVC makes, so this is not a per-stdlib difference |

## Driver

| Upstream | Rust | Status | Notes |
|---|---|---|---|
| LibSlic3rBackend::slice_model (headless C++ wrapper) | pipeline.rs, crates/slic3d | ported | load -> on-bed -> profile chain over `FullPrintConfig` -> centre -> apply/validate/process -> export -> statistics. One deliberate deviation, documented in the module doc: filament mm/g use the configured diameter/density instead of the wrapper's 1.75 mm / 1.24 constants. Multi-material (no wrapper counterpart): repeated `--stl`/`--filament`, `--object-filament`, `--object-position`, `--set`; filament presets merged as OrcaSlicer's CLI merges `--load-filaments`, `filament_map` sized, `is_BBL_printer` from `printer_model`. Not ported from that CLI: `arrange`, supplied through `--set`. The colour-derived flush matrix **is** ported: `build_config_multi` calls `flush_vol_calc::calc_flush_volumes_matrix` after the override loop (the selected colours arrive as `--set filament_colour=...`, where upstream reads them from `m_extra_config`) unless an override names `flush_volumes_matrix`, and only for more than one filament. One documented deviation from upstream's guard, which recomputes whenever colours were selected even over an existing matrix: `print::wipe_tower_tests` passes both, and its matrix overrides are the workaround for this having been unwired. Upstream's resize of `flush_multiplier` to the extruder count is not ported -- both oracles carry `0.3` from the machine preset, so there is no ground truth for it |

## Out of scope

| Upstream | Rust | Status | Notes |
|---|---|---|---|
| SLA/*, Emboss, CutSurface, Measure, Arrange, Feature/Interlocking, calib, AppConfig, Preset*, GCodeSender, Thumbnails, GCode/ConflictChecker | - | skipped | GUI / non-FDM / not needed headless (AGENTS.md rule 5) |
| GCode/TimelapsePosPicker.{hpp,cpp} | - | skipped | **not GUI-only**, which is how this row read before: it is a `GCode` member (GCode.hpp:536), initialised from `_do_export` (GCode.cpp:2398) and called from `process_layer` (GCode.cpp:4910), and its 612 lines are Clipper geometry over `Layer::lslices` and `PrintInstance` bounding boxes -- every dependency of which this port already has. Skipped on cost/benefit instead: all it produces is the *value* of `timelapse_pos_x`, `timelapse_pos_y` and `has_timelapse_safe_pos`, and exactly two v2.3.2 machine profiles reference any of the three (`Bambu Lab H2D 0.4 nozzle`, `Bambu Lab H2D Pro 0.4 nozzle`, both dual-nozzle). Every other `time_lapse_gcode` in the tree reads only `timelapse_type` and `layer_z`, so the 56-case corpus (51 P1S, 5 Ender-3 S1) loses nothing by its absence -- what it was losing was `insert_timelapse_gcode`'s template, now rendered (b1caee5). `gcode/export.rs` binds the three to `DefaultTimelapsePos` / `false`, which is what upstream's own `pick_pos_for_all_layer` returns for a by-object print; an H2D would therefore park at the plate origin rather than at a picked safe spot, and that is the one configuration where this port must not be trusted. Nothing blocks the port |
| MultiMaterialSegmentation.{hpp,cpp} | - | skipped | the multi-material painting-segmentation path (rule 5). **This is why painted fuzzy skin stays unsupported**, by the user's decision: `MultiMaterialSegmentation.cpp:2215` is the *only* consumer of `ModelVolume::fuzzy_skin_facets` at the pin, reached from `PrintObjectSlice.cpp:1200`, so wiring painted fuzzy skin means porting that whole path rather than setting a flag. `format/bbs_3mf.rs` still reads `paint_fuzzy_skin` into the annotation and then **refuses the project**, so it cannot be dropped in silence (`refuse_unsupported_painting`, pinned by `painted_fuzzy_skin_is_refused_rather_than_dropped`). The attribute occurs in 0 of 457 real archives surveyed; per-part fuzzy skin appears instead as a `<metadata key="fuzzy_skin">` config override, which *is* read. `paint_color` (MMU) is likewise read into `mmu_segmentation_facets` and unused, which is not refused: nothing consumes it and the part still slices as single-material |

---

## Known gaps

* **The four painted features, and what each one does.** "Silently ignored" is the outcome
  this project does not accept, so each attribute is accounted for here in one place. All four
  are *read* by `format/bbs_3mf.rs` into `ModelVolume`'s annotations and decoded by
  `triangle_selector.rs`; what differs is what happens next. Full evidence, including the
  oracle measurements, is in [PROJECT_3MF.md](PROJECT_3MF.md).

  | 3MF attribute | feature | read | acted on | a project carrying it |
  |---|---|---|---|---|
  | `paint_seam` | seam enforcers / blockers | yes | **yes** — `gcode/seam_placer/`'s `gather_enforcers_blockers`, verified end to end on the M4 cylinder | slices, with the painted seam |
  | `paint_supports` | support enforcers / blockers | yes | **yes** — `slice_mesh_slabs` + `PrintObject::project_and_append_custom_facets`, fed to all three support generators through `print/process.rs`; verified end to end on the M2 shelves, **including the vertical-facet half** (`m_vertical_enforcer_points`) | slices, with the painted support |
  | `paint_fuzzy_skin` | painted fuzzy skin | yes | no — out of scope by the user's decision (see the `MultiMaterialSegmentation` row) | **refused** at load |
  | `paint_color` | multi-material / MMU painting | yes | no — nothing in this port consumes it | slices as the single-material part OrcaSlicer would produce with one filament; **not** refused, and this is the one deliberate "read and unused" of the four |

  The one remaining refusal lives in `format::bbs_3mf::refuse_unsupported_painting`, pinned by
  its own test. `paint_color` is the commonest of the four in the wild by two orders of
  magnitude (40.7 M triangles across 95 of 457 real archives surveyed), which is why refusing
  it would be wrong: its absence changes nothing about a single-filament slice.

  What painted supports measure, in the project's own units: on `M2_overhang_shelves` with the
  Ender 3 S1 fixture profiles, `normal(manual)` supports nothing (0 mm²) and `normal(auto)`
  puts 13 556.8 mm² under the lower shelf and 27 233.2 mm² under the upper one. An ENFORCER
  painted on one shelf's underside reproduces that shelf's auto figure exactly and leaves the
  other at 0; a BLOCKER takes its own shelf to 0 and leaves the other's figure unchanged
  (`print_object::tests::a_painted_support_{enforcer,blocker}_*`). The oracle this stands in
  for is in [PROJECT_3MF.md](PROJECT_3MF.md): 1.106 MB of OrcaSlicer 2.3.2 G-code against a
  1.013 MB control for the enforcer case, and 1.013 MB against 1.201 MB for the blocker one.
  Painting changes no object slice, so an unpainted STL is untouched.

  **Painted *vertical* facets are the one case with its own oracle.** A vertical facet
  projects into neither slab set, so it reaches a support generator only through
  `TreeSupport::m_vertical_enforcer_points`, and only the two tree generators read it. Ground
  truth was produced by painting `paint_supports="4"` on the two triangles of
  `M2_overhang_shelves`' lower-shelf end wall (`x = -27.5`, vertical) inside a genuine
  OrcaSlicer 2.3.2 `--export-3mf` project, with `tree(manual)` + `tree_strong` and the Ender
  3 S1 / 0.20 mm Standard / Generic PLA fixtures:

  | | OrcaSlicer 2.3.2 | this port |
  |---|---:|---:|
  | `;TYPE:Support` sections, unpainted control | 0 | 0 |
  | `;TYPE:Support` sections, painted | **66** | **66** |
  | filament, unpainted control | 3058.18 mm | 3037.26 mm |
  | filament, painted | 3293.59 mm | 3263.86 mm |
  | filament the paint adds | 235.41 mm | 226.60 mm (-3.74%) |

  The structural claim matches exactly: a painted vertical wall produces support in a mode
  where nothing else does, and the section count is equal. 2.3.2 was also handed the project
  back for `--export-3mf` and reproduced both `paint_supports="4"` attributes byte-for-byte,
  which is evidence it parsed the hand edit rather than copying it. The 3.7% magnitude gap sits
  on top of a baseline this fixture pair already has: on the same control, with no support at
  all, this port is 0.68% under 2.3.2 through the 3MF path and 1.82% under it through the STL
  path. **No corpus case uses the Ender profiles**, so that baseline is uncovered; it is
  recorded under the gaps below rather than claimed as a support finding.

* **Print time runs ~0.08 s per layer low** against OrcaSlicer's own estimate (under 2% on
  every fixture; worst observed 1.81%). Filament length matches to ~0.0005%, filament
  weight matches within the two-decimal precision the header is printed with, and layer
  counts are exact on all 56 fixtures. The machine limits, including the Z-axis speed and
  acceleration clamp that governs layer-change hops, are verified to be loaded and
  applied, so the residue is elsewhere in the planner. The fixture harness pins the
  current worst case as a regression bound; it must be tightened, never relaxed.

  **This bound is `gcode_processor` re-timing OrcaSlicer's *own* G-code files, not the
  end-to-end estimate.** Slicing the same models ourselves and timing the result is a
  different measurement and is currently far worse; it is the first finding of
  `docs/ACCURACY.md`. Do not read the ±2% above as an accuracy claim for the slicer.

* **191 of 609 config options are consulted by nothing.** They parse, validate and take
  part in step invalidation, then change no output. `docs/OPTIONS.md` classifies every one
  of them and `tools/option_audit.py` gates the number in CI. It was 209 when the audit was
  taken; the wave-10 siblings have closed 18. The largest single item is
  the sixteen `filament_*` retract overrides, which are *not* a multi-material feature.

* Support path length is still short against the oracle (`docs/ACCURACY.md` finding 3);
  the support *layers* are exact.

## Deliberately preserved upstream quirks

Each is documented at its definition and pinned by a test, so that a future reader does
not "fix" it and silently diverge from OrcaSlicer's output:

* `Geometry::segment_segment_intersection` initialises its `denom_is_positive` flag
  inverted, so a crossing with a positive denominator reports no intersection, and the
  one case that does return a point yields it mirrored through `p1`.
* `Geometry::to_range_pi_pi` rounds half away from zero, sending odd multiples of PI to
  `-PI` and tripping upstream's own assert.
* `objparser`'s face handler pushes each vertex as it parses, so a malformed later index
  leaves the earlier ones behind.
* A G-code dwell reaches `calculate_time`, which returns early with fewer than two queued
  blocks, so such a dwell contributes no time at all.
* `IndexedLinesDistancer::closest_point_to_origin` casts the query origin down to the
  line's own scalar before measuring.
* `Box2::squared_exterior_distance` accumulates in the box's scalar, mirroring Eigen.
* `bridge_over_infill` sorts `polygon_sections` with `a.a.y() < b.b.y()`, nudges a zero
  bridging angle to `0.001`, and creates then immediately reclassifies
  `stSecondInternalBridge`.

---

## History

Kept because it records *why* something is the way it is, not what state it is in. For
state, read the table above.

### Accuracy harness (wave 6)

Accuracy against the 56 OrcaSlicer 2.3.2 ground-truth files is measured in
`docs/ACCURACY.md` (regenerate with `python tests/acceptance/run_accuracy.py`, or
`--report-only` to re-render from the JSON already on disk).

### What the accuracy measurement forced (wave 7)

* The claim that print time was dominated by the missing cooling buffer, and that the
  deltas were negative, no longer holds in either half. With cooling wired, print time
  runs **long** on almost every comparable case and is the largest divergence in the
  report; it is being diagnosed separately and no cause is attributed here.
* The BBL bundle's process chain inherits `support_type = tree(auto)` while every P5
  ground-truth file records `normal(auto)`, so `tests/fixtures/.../P5_with_supports.json`
  pins the support type the oracle used. The two large layer-count misses this project
  carried for two waves were that fixture mismatch, not a missing port. Pinned by
  `print_object::tests::m2_p5_reproduces_the_oracles_support_z_ladder` and its M3 twin,
  which assert the merged object+support Z ladder against the ground-truth G-code's own
  `; Z_HEIGHT:` values.

### The scarf joint seam (wave 9)

Eleven of twelve seam options are live: `seam_slope_type`, `_conditional`,
`_start_height`, `_entire_loop`, `_min_length`, `_steps`, `_inner_walls`,
`scarf_angle_threshold`, `scarf_joint_flow_ratio`, `scarf_joint_speed`, `wipe_on_loops`.

`scarf_overhang_threshold` is wired and read but unreachable: the seam placer's
comparators avoid overhanging candidates. Measured 618 external loops across M2/M11/M12
under two placement modes, none with a positive seam overhang, so any positive threshold
passes. Not a defect.

`PerimeterGenerator.cpp` at this pin never constructs a sloped loop and never mentions
`seam_slope_type`; the whole feature lives in `GCode.cpp`. A caveat previously recorded
against the perimeter generator was wrong. `GCode.cpp:6634` is a second sloped emission
site inside the variable-speed overhang branch, which this port has not landed; it will
need the same treatment when that arrives.

### Corrections made during reconciliation (wave 10)

Every row above was checked against the code. Nineteen rows changed status, eight modules
that had no row in any table gained one, and a further nine rows kept their status but
lost a stale note.

The wave sections were not reliable either, and the instruction to treat them as
authoritative was itself wrong. Three of their claims were stale, all three in the
pessimistic direction:

* `GCode/SpiralVase` was recorded twice as "ported but **not** wired", and wave 7 charged
  the one remaining layer-count miss (M8-P10) to it. It is wired: `export.rs` builds it
  under `spiral_mode` and computes the per-layer `spiral_vase_enable`, and the gate
  condition is the faithful port of upstream's. Whatever M8-P10 costs now, it is not this.
  `docs/ACCURACY.md` finding 5 ("The spiral vase filter is not wired into the export
  driver") is stale for the same reason; that file is regenerated from a measurement run
  and was not edited here.
* `Support/TreeSupport` was recorded as `partial`, with the BBS `TreeSlim`/`TreeStrong`/
  `TreeHybrid` styles "still todo and yield no support rather than wrong support". They
  are a 5,400-line module, `support/tree_support.rs`, and `Print::object_generate_support_material`
  dispatches to it.
* `Support/SupportSpotsGenerator` was `todo`. It is ported in full, and the reason it
  looks small is that most of the upstream file is inside a block comment at this pin.

The most wrong rows in the original first table were the fourteen that still read `todo`
for modules later waves had landed: `Support/*`, `Brim`, `GCodeWriter`, `GCode.{hpp,cpp}`,
`GCode/CoolingBuffer`, `GCode/SeamPlacer`, `GCode/AvoidCrossingPerimeters`,
`GCode/SpiralVase`, `GCode/ToolOrdering`, `GCode/PressureEqualizer`, `GCode/FanMover`,
`GCode/PostProcessor`, `PlaceholderParser` and `Geometry/Voronoi*, MedialAxis`. Four more
read `partial` for work that is complete (`ExtrusionEntityCollection`, `Layer`,
`LayerRegion`, `Slicing`). Only `GCode/WipeTower*` was correctly `todo`.

One row moved the other way. `PrintApply.cpp` read `ported`; it is `partial`, because
`compute_filament_override_value` is not ported and that silently discards a filament
profile's retraction settings. The option audit found it, not the ledger.

One caveat this reconciliation could not resolve: `crates/slic3r-core/src/print_object/mod.rs`
carries its own "live vs stubbed" table in the module header, and that table is now stale
in three rows (`bridge_over_infill`, `posSupportMaterial`, `posEstimateCurledExtrusions`
are all live). That file belongs to another agent under AGENTS.md rule 9, so it was left
alone and recorded here instead.
