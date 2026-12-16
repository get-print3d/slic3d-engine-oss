# What an OrcaSlicer project file carries, and what this port reads

Audit of the `.3mf` **project** container as OrcaSlicer 2.3.2 writes it, against
`crates/slic3r-core/src/format/`. Upstream references are `file:line` in
`third_party/OrcaSlicer` at tag `v2.3.2` (commit `c724a3f5f5`) — the release that produced
the 56-case ground-truth corpus.

## Summary

`Model::read_from_archive` (`src/libslic3r/Model.cpp:385-396`) sends a `.3mf` to
`load_3mf` (`Format/3mf.cpp`) **only** when `PrusaFileParser::check_3mf_from_prusa` says
PrusaSlicer wrote it. Everything else — every file OrcaSlicer or Bambu Studio itself
saves — goes to `load_bbs_3mf` (`Format/bbs_3mf.cpp`, 9126 lines at the pin).

**This port now matches that routing, and the audit below predates it.** The audit was
written when `format/threemf.rs` (a port of `3mf.cpp` only) was the port's *sole* 3MF
reader and `model.rs` sent every `.3mf` to it, which made every OrcaSlicer project fail to
load outright:

```
### base_two.3mf        (a plain `orca-slicer --export-3mf` of two STLs, 2.3.2)
  ERROR: Runtime("Found component with invalid object id")
```

The cause was structural: a 2.3.2 project puts each mesh in its own part file and
references it from the main model file with the 3MF Production extension, and `load_3mf`'s
entry filter (`starts_with("3d/") && ends_with(".model")`) matches *both* `3D/3dmodel.model`
and `3D/Objects/*.model`, parsing each as an independent document. The main document is
reached first, its `<component objectid="1">` resolves against nothing, and
`_create_object_instance`'s id check throws. That is why `bbs_3mf.rs` exists.

Today `Model::read_from_file` sends every `.3mf` to `load_bbs_3mf`, as upstream's does
(`Model.cpp:320`), and `Model::read_from_archive` carries the `check_3mf_from_prusa` fork.
So the "read today" column of *The container* below describes the pre-`bbs_3mf` state; the
per-feature table in *Read vs dropped* has the current answer in its own `read` column.

**The pipeline takes the fork.** `pipeline::load_input_model` sends a `.3mf` through
`Model::read_from_archive` and anything else through `Model::read_from_file`, so an uploaded
PrusaSlicer-family project is read by `format/threemf.rs` — the port of PrusaSlicer's own
`3mf.cpp` — and every other `.3mf` by `format/bbs_3mf.rs`. That is upstream's *GUI* shape
(`Plater.cpp:5852` opens a project with `read_from_archive`, `:6411` imports a mesh with
`read_from_file`) rather than upstream's CLI shape, which passes everything to
`read_from_file` (`OrcaSlicer.cpp:1551`) and therefore sends a PrusaSlicer project to the BBS
reader. The deciding difference is who sends the file: OrcaSlicer's CLI is handed projects by
OrcaSlicer, and this engine is handed whatever the uploader's slicer wrote. The cost is one
extra read of `3D/3dmodel.model`, for the probe, and only for a `.3mf` input.

Before that, `read_from_archive` had no caller outside the tests, so `format/threemf.rs` —
25 ported, tested functions — could not run in production at all, and was a baselined entry
in `tools/coverage_diff_baseline.json`. The entry is gone and
`tools/coverage_corpus.json`'s `model_3mf_prusa` case keeps it that way: it slices
`tests/fixtures/models/prusa_project.3mf`, the generated PrusaSlicer-shaped fixture described
in `tests/fixtures/models/generate_prusa_project_3mf.py`.

### What the probe does and does not recognise

`check_3mf_from_prusa` (`3mf.cpp:287-324`) is two questions, and the port now asks both in
upstream's order:

1. **Is there a `3D/_rels/3dmodel.model.rels`?** Then the answer is no, without the model XML
   being parsed at all. That entry is the 3MF Production extension's relationship part — the
   marker of a project whose geometry lives in `3D/Objects/*.model` — and it is present in
   **390 of the 457** archives surveyed below and in **none** of the four PrusaSlicer-family
   ones.
2. Otherwise, does `3D/3dmodel.model` hold a `<metadata>` whose `name` *contains*
   `Application` and whose text *contains* `PrusaSlicer`? Upstream matches by substring
   (`str.find(…) != npos`, `3mf.cpp:326-342`) and never clears the "this is the Application
   key" flag, so once one has been seen every later text node is tested too. Both quirks are
   kept; both only widen the answer.

The port previously tested `starts_with("PrusaSlicer") || starts_with("Slic3r")` and skipped
the production-extension short-circuit. On the 457 real archives the two agree, because the
only `Slic3r`-spelled generator in the wild is `SuperSlicer-2.4`, which neither form matches.

**SuperSlicer is not recognised, and that is upstream's answer.** `"SuperSlicer-2.4"`
contains neither string, so the two SuperSlicer projects in the survey go to
`format/bbs_3mf.rs` even though they carry `Metadata/Slic3r_PE.config`. It costs them
nothing that matters here: measured on both files, the two readers return the same volumes
with the same facet counts (2008 / 1306 / 1870 / 12800 and 16702), and the only difference is
that `threemf.rs` recovers the object names from `Slic3r_PE_model.config` (`Body1`,
`main_body.stl`) where `bbs_3mf.rs` invents `Object_1…4`. The embedded print config is
dropped either way — pricing comes from the shop's own profile chain, never from a config a
customer uploaded.

Measured end to end through the release CLI on the four real PrusaSlicer-family archives
(read-only, in place): `LifeSavers_Top.3mf` 164 layers, `Prusacaster guitar.3mf` 900 layers,
`dice tower cup.3mf` 530 layers, and `Stealthburner_CW2_LDOPCB.3mf` **fails** with "No layers
were detected". That last one is not a reader or routing defect and predates this change: it
is a SuperSlicer file, so it took `bbs_3mf.rs` before and after, and the probe above shows
both readers load its four objects and all 17 984 facets. Something downstream of loading
drops it — its `<build>` places four items at z = 42.2 / 10.93 / 0 / 12.35 with one rotated
90° about Y — and it is left as an open finding rather than guessed at.

## Hostile archives

The container readers are the first thing a customer's upload reaches, so they are also the
cheapest thing to attack. Upstream bounds nothing: `3mf.cpp` and `bbs_3mf.cpp` hand every
entry to miniz and read whatever comes back. `crates/slic3r-core/src/format/archive.rs` is
the port's answer — not a port of anything, and the only module under `format/` that is not —
and both readers now open their container through it. It caps the entry count, the bytes one
entry may produce and the bytes one archive may produce in total; it refuses a traversing or
absolute entry name, which `bbs_3mf.cpp` does for its classification loop and `3mf.cpp` does
nowhere; and it clamps the read buffer, because both readers used to size it from the
*declared* uncompressed size, where a 200-byte archive can declare 4 GB.

The limits are set from this survey, re-measured over the same 457 archives for this change:

| measured | value |
|---|---:|
| uncompressed bytes in one archive, largest (`deadpool_mask.3mf`) | 909 246 197 |
| uncompressed bytes in one archive, median / 99th percentile | 12 223 689 / 441 546 497 |
| uncompressed bytes in one entry, largest (one `3D/Objects/*.model`) | 452 947 794 |
| entries in one archive, most | 214 |
| deflate ratio, highest on a real file (`Uzi Jesus.3mf`) | 13.4x |
| uncompressed bytes over all 457 | 22 858 279 885 |
| entry names over all 457 | 13 746 |
| entry names the traversal guard refuses | **0** |

So the caps are 4096 entries, 1 GiB per entry and 2 GiB per archive: 19x, 2.4x and 2.4x the
largest real file. Deflate's worst case is about 1032:1, which is 77x the worst ratio any of
these 457 files reaches, so a 4 MB upload can decompress to 4 GB — and now does not.
`archive.rs`'s module documentation carries the same table next to the constants.

XXE and the billion-laughs expansion are **not** reachable, and this was checked rather than
assumed: `quick-xml` 0.41 hands a `<!DOCTYPE>` back as an opaque `Event::DocType` and never
parses its internal subset, and attribute values are resolved with
`normalized_value_with(version, 1, resolve_predefined_entity)` — depth one, and a resolver
that knows only `amp` / `lt` / `gt` / `apos` / `quot` and numeric character references. A
declared entity therefore does not exist as far as the parser is concerned, and a reference
to one is an error the readers turn into an empty value.
`format::threemf::tests::the_xml_reader_expands_no_entities_at_all` feeds both classic
payloads to the real reader and reads the empty names back out.

## How the evidence was built

`tools/orca_oracle.py` drives the installed 2.3.2 headless CLI; its `--export-3mf` produces
a genuine project. **The 2.3.2 CLI cannot paint, cannot add a modifier volume, cannot add
per-layer custom G-code and cannot move an object to another plate**, so every case below
was produced by rewriting the XML entries of a real export by hand. Each edit was then
handed back to 2.3.2 to prove the slicer accepts it:

* re-sliced (`--slice 0`), and
* for every painted case, re-exported (`--export-3mf`) and the paint attribute read back out
  of the new archive — 2.3.2 reproduced each `paint_supports` / `paint_seam` /
  `paint_fuzzy_skin` string byte-for-byte, which proves it parsed the hand edit into a
  `FacetsAnnotation` rather than ignoring it.

The baseline is a two-object export (`M1_calibration_cube_20mm.stl` and
`M2_overhang_shelves.stl`, P1S / 0.20 mm Standard / Generic PLA fixture profiles) plus a
one-object export of `M4_thin_wall_cylinder.stl` for the seam cases. Scripts and archives
live in this session's scratchpad, not in the repo; nothing was copied out of the user's
own files.

## The container

A 2.3.2 `--export-3mf` of two STLs contains exactly:

| entry | what it carries | read today |
|---|---|---|
| `3D/3dmodel.model` | core 3MF XML. Objects are `<components>` *only*, each `<component p:path="/3D/Objects/<name>.stl_N.model" objectid="N">`; `requiredextensions="p"`. `<build>` holds one `<item>` per instance with `transform` and `printable`. | parsed, then **throws** |
| `3D/Objects/*.model` | one part file per mesh: `<object id><mesh><vertices>/<triangles>`. Paint attributes live on `<triangle>` here. | parsed as if it were a whole separate document |
| `Metadata/model_settings.config` | per-object and per-part settings, part subtype, volume matrices, `source_*`, `mesh_stat`, **plates**, assembly | not read (we look for `Metadata/Slic3r_PE_model.config`) |
| `Metadata/project_settings.config` | the entire print config as **JSON** (594 top-level keys in the fixture export, 43 KB) | not read (we look for `Metadata/Slic3r_PE.config`, which is `; key = value` lines) |
| `Metadata/slice_info.config` | `<header>` client type/version; after a GUI slice, per-plate `<plate>` with filament usage | not read |
| `Metadata/plate_N.png`, `plate_no_light_N.png`, `top_N.png`, `pick_N.png`, `plate_N_small.png` | thumbnails | not read (correctly — not needed headless) |
| `[Content_Types].xml`, `_rels/.rels`, `3D/_rels/3dmodel.model.rels` | OPC plumbing | not read |

Not in a CLI export, but written by the GUI and read by `load_bbs_3mf`:
`Metadata/custom_gcode_per_layer.xml`, `Metadata/layer_config_ranges.xml`,
`Metadata/layer_heights_profile.txt`, `Metadata/brim_ear_points.txt`,
`Metadata/cut_information.xml`, the embedded presets
(`Metadata/{print_setting_,process_settings_,filament_settings_,machine_settings_}*`) and
`Auxiliaries/`.

Note the names differ from the PrusaSlicer ones `3mf.cpp` uses, and so do the paint
attributes: `paint_supports` / `paint_seam` / `paint_fuzzy_skin` / `paint_color`
(`bbs_3mf.cpp:316-320`), **not** `slic3rpe:custom_supports` / `slic3rpe:custom_seam`
(`3mf.cpp`). The port's `threemf.rs` does not read either set.

## Read vs dropped, per feature

`read` = after the BBS container reader of this batch; `before` = the state the audit found.

| project feature | archive location | upstream reader | before | after this batch |
|---|---|---|---|---|
| object + instance geometry | `3D/3dmodel.model` + `3D/Objects/*.model` | `bbs_3mf.cpp:4156`, `:5299`, `_generate_volumes_new` | **nothing — load fails** | read |
| per-object settings | `model_settings.config` `<object><metadata key=…>` | `bbs_3mf.cpp:4890-4925` | dropped | read |
| per-volume settings | `model_settings.config` `<part><metadata key=…>` | `bbs_3mf.cpp:5042-5075` | dropped | read |
| volume type (`normal_part` / `modifier_part` / …) | `<part subtype=…>` | `bbs_3mf.cpp:4156-4157` | dropped | read |
| volume matrix, `source_*`, `mesh_stat` | `<part>` metadata | `bbs_3mf.cpp:4907-4922` | dropped | read |
| the print config | `project_settings.config` (JSON) | `bbs_3mf.cpp` `_extract_project_config_from_archive` | dropped | read |
| plates and which instances are on them | `model_settings.config` `<plate>` / `<model_instance>` | `bbs_3mf.cpp:4258-4330` | dropped | read into `PlateData` |
| per-layer custom G-code | `custom_gcode_per_layer.xml` | `bbs_3mf.cpp` → `Model::plates_custom_gcodes` | dropped | read |
| painted support enforcers / blockers | `paint_supports` on `<triangle>` | `bbs_3mf.cpp:3685`, `:4891` | dropped | read **and wired** — the projection landed, see below |
| painted seams | `paint_seam` | `bbs_3mf.cpp:3685`, `:4893` | dropped | read **and wired** |
| painted fuzzy skin | `paint_fuzzy_skin` | `bbs_3mf.cpp:4897` | dropped | **read, refused** — out of scope, see below |
| painted filament (MMU) | `paint_color` | `bbs_3mf.cpp:4895` | dropped | read, unused (MMU skipped) |
| variable layer height | `layer_heights_profile.txt` | `bbs_3mf.cpp` | dropped | read |
| per-Z config ranges | `layer_config_ranges.xml` | `bbs_3mf.cpp` | dropped | read |
| negative volumes (`<object type="other">`) | the part file | `bbs_3mf.cpp:428-433` | — | read (the two-entry `BBS_VALID_OBJECT_TYPES`, not `3mf.cpp`'s one-entry list) |
| brim ear points | `brim_ear_points.txt` | `bbs_3mf.cpp` | dropped | not read |
| embedded project presets | `Metadata/*_settings_*` | `bbs_3mf.cpp` | dropped | not read (GUI preset system) |
| assembly view transforms | `<assemble>` | `bbs_3mf.cpp` | dropped | not read (GUI-only, rule 5) |
| thumbnails, OPC plumbing, `Auxiliaries/` | — | — | dropped | not read (not needed headless) |

## The cases, and what 2.3.2 does with them

Motion lines = G/M/T lines; "hunks" = differing `unified_diff` hunks at `n=0`.

| case | edit | 2.3.2 accepts | effect on 2.3.2 output |
|---|---|---|---|
| `c1_settings` | `wall_loops=4` on the cube object, `sparse_infill_density=40%` on the shelves object, `wall_loops=5` on the shelves' part | yes | 1.80 MB vs 1.01 MB baseline — per-object settings are honoured |
| `c2_modifier` | a 10 mm cube added as a second `<component>` of the cube object, `<part subtype="modifier_part">` with `sparse_infill_density=90%` | yes | 1.32 MB vs 1.01 MB |
| `c3_enf` | `paint_supports="4"` (ENFORCER) on the two facets of the shelves' z=0 underside, `enable_support=1`, `support_type=normal(manual)` | yes | 1.106 MB vs the 1.013 MB same-config control: support exists **only** where painted |
| `c3_blk` | `paint_supports="8"` (BLOCKER) on the shelves' four overhang-underside facets, `enable_support=1`, `support_type=normal(auto)` | yes | 1.013 MB vs the 1.201 MB same-config control: the auto support is removed |
| `c4_seam` | `paint_seam="4"` on the cube's whole +Y face | yes (round-trips) | **no change** — the default seam already sits on a corner of that face, so this case proves parsing, not behaviour |
| `c4b_seam_enf` | `paint_seam="4"` on an 8-facet wedge at 165°–195° of the cylinder | yes | +364 motion lines, 1545 differing hunks; the outer perimeter's loop start, which sat at 195°–210° on all 400 loops of the baseline, no longer does |
| `c4b_seam_blk` | `paint_seam="8"` on that same wedge | yes (round-trips) | byte-identical motion — correct: the seam was never in that wedge |
| `c4c_seam_blk_all` | `paint_seam="8"` on the other 88 outer facets | yes | 1497 hunks vs baseline; same class of change as the enforcer case (1123 hunks between the two) |
| `c5_customgcode` | a hand-written `Metadata/custom_gcode_per_layer.xml`: `type="1"` (PausePrint) at z=2.2 and `type="4"` (Custom, `M117 halfway`) at z=6.2 | yes | `M400 U1` and `M117 halfway` appear in the output, plus six `M73 C*` remaining-time lines; 8 hunks, +8 motion lines |
| `c6_plate2` | the cube's instance moved to a second `<plate>` (`plater_id=2`), repositioned to plate 2's origin, plate-2 thumbnails added | **no — 0xC0000005** | not measurable; see the caveat below |
| `c7_fuzzy` | `paint_fuzzy_skin="4"` on the cube's +Y face | yes (round-trips) | no change to motion with `fuzzy_skin=disabled_fuzzy` |

### Caveats in the evidence

* **`c5_customgcode` took two attempts, and the first failure is instructive.** The plate a
  `<plate>` block applies to is named by a child *element*, `<plate_info id="N"/>` — not by a
  `<metadata key="plater_id">` as in `model_settings.config`. A first attempt used the
  latter; `_extract_custom_gcode_per_print_z_from_archive` left `plate_id == -1` and
  `continue`d, so 2.3.2 loaded and sliced the project with the whole file silently ignored
  and the re-export dropped it. With `<plate_info>` the oracle emits the G-code. The reader
  must also handle the two shapes upstream accepts (`bbs_3mf.cpp:3182-3209`): with no
  `<plate>` element at all the whole tree is read as plate 1, and `<layer>` without a `type`
  attribute is the pre-2.2.0 PrusaSlicer form, where the type is inferred from `gcode`
  (`M600`→ColorChange, `M601`→PausePrint, `tool_change`→ToolChange, else Custom) and `extra`
  comes from `color` for a pause or from `gcode` for a custom.
* **`c6_plate2` has no oracle.** Handed a hand-built two-plate project, 2.3.2's CLI dies
  with an access violation inside `PartPlateList::load_from_3mf_structure` — GUI code, not
  libslic3r. The plate structure in this document is therefore taken from the writer
  (`bbs_3mf.cpp:7730-7811`) and the reader (`bbs_3mf.cpp:4258-4330`), and from the single
  plate a CLI export does write, not from a sliced multi-plate oracle.
* **`c4_seam` and `c7_fuzzy` show no behavioural change** by construction (see the table).
  They are parse evidence. `c4b` / `c4c` carry the behavioural claim for seams.
* Every painted case was verified by round trip, which is evidence that 2.3.2 *parsed* the
  attribute, not merely that it copied the archive: the exporter writes the string back out
  of the in-memory `FacetsAnnotation`
  (`bbs_3mf.cpp:7125` `volume->supported_facets.get_triangle_as_string(i)`).

### The paint bitstream, confirmed

`FacetsAnnotation::get_triangle_as_string` / `set_triangle_from_string`
(`Model.cpp:3466-3516`) encode one hex digit per nibble, read **right to left**, each nibble
LSB-first. Bits 0-1 of a nibble are the number of split sides; when that is 0, bits 2-3 are
the state. So an unsplit whole triangle is `"4"` = state 1 and `"8"` = state 2. The audit
confirms that empirically from both ends: `"4"` on a downward facet produced support under
exactly that facet and `"8"` removed it, and both strings came back unchanged through a
2.3.2 round trip.

## What 457 real projects look like

The audit also surveyed every `.3mf` sitting in the user's `Downloads` directory, read-only
(the user approved that; nothing was copied into the repo). 457 archives, 4.18 GB, all of
them opening cleanly as zips. This is the corpus the reader actually has to survive, and it
contradicts several things a reader written only against a CLI export would assume.

| | |
|---|---:|
| archives | 457 |
| `3D/3dmodel.model` present | 457 |
| BBS/Orca-shaped (`project_settings.config` + `model_settings.config`, which co-occur exactly) | 403 |
| PrusaSlicer-family (`Slic3r_PE*.config`) | 4 |
| neither — plain 3MF from CAD, or Cura | 50 |
| geometry externalised into `3D/Objects/*.model` (`<components>` + `p:path`) | 390 |
| inline `<mesh>` only | 54 |
| **both inline `<mesh>` and `<components>` in the same document** | 6 |
| no geometry at all (empty `<resources/>`, a sliced `plate_N.gcode` instead) | 7 |
| multi-plate (`>1 <plate>`; up to 24 plates, and plates can outnumber objects) | 159 of 403 |
| `Metadata/custom_gcode_per_layer.xml` | 41 |
| at least one paint attribute | 179 |

Paint attributes, counted over every `*.model` entry:

| attribute | painted triangles | archives |
|---|---:|---:|
| `paint_color` (MMU) | 40,682,067 | 95 |
| `paint_supports` | 2,480,901 | 48 |
| `face_property` | 1,360,743 | 68 |
| `paint_seam` | 89,083 | 11 |
| **`paint_fuzzy_skin`** | **0** | **0** |

Things the reader must tolerate, each seen in this corpus:

* `<metadata name="Application">` **absent** (50 archives) — generator detection cannot rely
  on it. BambuStudio writes two incompatible version shapes, zero-padded
  `BambuStudio-01.10.01.50` (395) and short semver `BambuStudio-2.2.0` (6).
* `Metadata/Slic3r_PE.config` is written by **SuperSlicer** as a compatibility alias (2 of
  the 4 "PrusaSlicer" hits), alongside `Metadata/Slic3r.config`,
  `Metadata/SuperSlicer.config` and their `*_model.config` variants.
* `<component>` with **no `p:path`**, referencing an `objectid` in the same document
  (6 archives, 15 components) — exactly the 6 that mix inline meshes and components.
* every one of the 1,977 `p:path` values is **absolute with a leading `/`**, and none dangle.
* **45 of 390** sampled `3D/Objects/*.model` part files carry their **own `<build>`** element,
  which is not the project's build plate.
* `<plate_info id>` in `custom_gcode_per_layer.xml` is **sparse** (ids 3, 4, 7, 11, 12, 13
  observed) and a `<plate>` may hold **no `<layer>`** at all (4 archives).
* `project_settings.config` ranges from **17 to 581** top-level keys; stub profiles exist
  (two third-party `Hitme3D` files at 17 keys, five old BambuStudio "Draft" files at 19-45),
  so no key may be required to be present. Every value is a string or an array of strings.
* `<part subtype=>` takes five values in the wild: `normal_part` (396 archives),
  `negative_part` (25), `modifier_part` (11), `support_blocker` (10), `support_enforcer` (1).
* the `<object>` / `<part>` metadata key sets are open-ended — 56 and 28 distinct keys here.
  Only `name` and `extruder` (`<object>`) and `name`, `matrix`, `source_*` (`<part>`) are
  near-universal. `source_in_inches` / `source_in_meters`, which scale the mesh, appear in
  only 7 and 3 archives.
* entry names contain CJK and accented Latin characters, spaces, `+`, `#`, `%`, `&`, `(`,
  `)`, `,`, zero-length directory entries, and one malformed
  `plate_1.png;filename*=utf-8''plate_1.webp`.
* a single archive reaches **4.46 M** painted triangles, so the paint strings cannot be held
  per triangle as owned `String`s without thought.

The `paint_fuzzy_skin` row is the useful one for scope: it is in the schema and in
`bbs_3mf.cpp`, and it occurs in none of 457 real files. Per-part fuzzy skin appears instead
as `<metadata key="fuzzy_skin">` in `model_settings.config` (1 archive), which is an ordinary
config override and is read.

## Does it read real files?

Of the 457 archives surveyed, 50 were sampled and handed to the new reader. The first run
failed on 5 of them — every one a project containing a **negative volume**, which BambuStudio
stores as `<object id="N" type="other">` in the part file. `BBS_VALID_OBJECT_TYPES`
(`bbs_3mf.cpp:428-433`) has *two* entries, `"model"` and `"other"`; `3mf.cpp`'s list has only
`"model"`, and that is the list the port had copied. An unrecognised type leaves
`m_curr_object` null and `_handle_end_object` fails the whole load.

With that fixed: **47 of 50 load, 0 fail**, and the remaining 3 are the painted-support
refusal below. The same check over the whole 457-file set is in the report that accompanies
this document.

## Painted supports are wired

`paint_supports` is read into `ModelVolume::supported_facets`, and the whole chain under it
works — `FacetsAnnotation::get_facets_strict` decodes enforcers and blockers through the
ported `TriangleSelector`. What is missing is one primitive.

`PrintObject::project_and_append_custom_facets` (`PrintObject.cpp:4301-4347`) projects the
painted facets onto the layer stack with
`slice_mesh_slabs(custom_facets, zs, trafo, nullptr, &projected, vertical_points, …)` —
"Support blockers or enforcers. Project downward facing painted areas upwards to their
respective slicing plane." Its three callers are
`Support/SupportMaterial.cpp:1332-1333`, `Support/TreeSupport.cpp:973-974` and
`Support/TreeSupport3D.cpp:205-206`, all with `seam = false`; the `seam = true` branch is dead
at this pin, which is why painted seams do not come through here at all.

`slice_mesh_slabs` (`TriangleMeshSlicer.cpp:2058-2158`) and the three helpers it is built
from — `slice_facet_with_slabs` (`:587-906`), `slice_slabs_make_lines` (`:911-975`) and
`make_slab_loops` (`:1537-1661`) — **are now ported**, in
`crates/slic3r-core/src/triangle_mesh_slicer.rs`. (The line ranges this document carried
before, `:911-1535` and `:1537-2056`, were stale: the family is about 610 lines at the pin,
not 1 200.) `project_and_append_custom_facets` is ported in `print_object/mod.rs`, paired with
`slice_support_{enforcers,blockers}()` the way all three support generators pair them, and
`print/process.rs` hands the result to the generator it selects. The refusal in
`format::bbs_3mf::refuse_unsupported_painting` is gone; only painted fuzzy skin is still
refused.

The oracle numbers above — 1.106 MB of G-code for the enforcer case against a 1.013 MB
same-config control, 1.013 MB for the blocker case against a 1.201 MB one — are byte counts
of OrcaSlicer's own output, which no independent engine reproduces. What they stand for is
reproduced instead, and more sharply, in
`print_object::tests::a_painted_support_{enforcer,blocker}_*`: on the same
`M2_overhang_shelves` shape, with the Ender 3 S1 / 0.20 mm Standard / Generic PLA fixture
profiles,

| run | lower shelf | upper shelf |
|---|---:|---:|
| `normal(manual)`, unpainted | 0 mm² | 0 mm² |
| `normal(auto)`, unpainted | 13 556.8 mm² | 27 233.2 mm² |
| `normal(manual)` + ENFORCER on the lower underside | 13 556.8 mm² | 0 mm² |
| `normal(manual)` + ENFORCER on the upper underside | 0 mm² | 27 233.2 mm² |
| `normal(auto)` + BLOCKER on the lower underside | 0 mm² | 27 233.2 mm² |
| `normal(auto)` + BLOCKER on the upper underside | 13 556.8 mm² | 0 mm² |

(total support-island area over every support layer, inside each shelf's X band.) An enforcer
reproduces the automatic run's support under the shelf it is painted on to the last digit and
produces none anywhere else; a blocker removes exactly that and leaves the other shelf's
support unchanged. 48 of 457 real archives carry the attribute.

Object slices are untouched by painting — `project_and_append_custom_facets` only ever reads
`supported_facets`, which is empty for an STL. Measured rather than assumed: the 56 corpus
G-code files this batch produces are **byte-identical** to the 56 produced at the commit
before it (`0c4a6cb`), and the corpus stays 56/56.

`m_vertical_enforcer_points`, the second output `TreeSupport` asks
`project_and_append_custom_facets` for (`TreeSupport.cpp:973`, consumed at `:3211` and
`TreeSupport3D.cpp:3408`), is produced by `slice_mesh_slabs` and plumbed through
`project_and_append_custom_facets`, but `SupportObjectView` has no field to carry it into the
tree generators, so `print/process.rs` passes `None`. That view lives in `support/`.

## Painted seams are wired

`gather_enforcers_blockers` (`SeamPlacer.cpp:711-740`) was already ported in full and simply
had nothing to read. It now collects each seam-painted volume's ENFORCER and BLOCKER facets,
transforms them by `trafo_centered() * volume matrix` with `fix_left_handed` (upstream's
"ORCA: Keep normals outward when mirroring seam enforcers") and merges them into the two
meshes `is_enforced` / `is_blocked` raycast against.

Verified through the real pipeline on the same `M4_thin_wall_cylinder` the audit measured
against 2.3.2: an enforcer wedge at 170°-210° moves all 200 layers' seams into it from the
~22° they use unpainted, and a blocker over the wedge the unpainted seam uses pushes all 200
out of it (`gcode::seam_placer::tests::a_painted_seam_{enforcer_pulls_the_seam_into_its_wedge,
blocker_pushes_the_seam_out}`).

Reaching that code for the first time exposed a latent upstream bug worth recording:
`SeamPlacer.cpp`'s `patch_len` lambda mixes `patches_starts_ends`' *absolute* point indices
with `perimeter_size`'s *relative* count, so its wrapping branch underflows for any perimeter
but a layer's first. On `size_t` that wraps to a huge number and the patch wins; Rust's debug
overflow check panicked instead. The port keeps the wraparound (`wrapping_sub` /
`wrapping_add`) so it keeps producing what upstream produces.

## Painted fuzzy skin is out of scope

The user has decided painted fuzzy skin stays unsupported. The reason is upstream's: the
only consumer of `ModelVolume::fuzzy_skin_facets` at the pin is
`MultiMaterialSegmentation.cpp:2215`, reached from `PrintObjectSlice.cpp:1200`, i.e. the
multi-material painting-segmentation path this port skips under AGENTS.md rule 5. Wiring it
means porting that path, not setting a flag.

The reader still parses `paint_fuzzy_skin` and the project is then **refused** — dropping it
silently is the failure mode to avoid. See `docs/LEDGER.md`'s `MultiMaterialSegmentation` row
and `format::bbs_3mf::refuse_unsupported_painting`, which is now the only refusal there.

## A PrusaSlicer volume's matrix was being dropped

Found while auditing the two readers against each other, and fixed in the same batch as the
slab family. `3mf.cpp`'s `_generate_volumes` reads a `<volume>`'s `matrix` metadata with
`Slic3r::Geometry::transform3d_from_string` (`3mf.cpp:2096`, `Geometry.cpp:731`): **16**
space-separated numbers in row-major order, which is exactly what the writer emits
(`3mf.cpp:3133-3141`, `matrix(r, c)` for `r, c in 0..4`). `format/threemf.rs` was handing that
string to `transform_from_3mf_specs_string`, the **12**-number column-major parser for the
`transform` *attribute* of a `<component>` or `<item>` — a different string entirely. The
wrong parser sees 16 elements where it wants 12, gives up and returns the identity, so every
per-volume matrix in a PrusaSlicer-family project was silently lost. The module's round-trip
fixture carried a 12-number `matrix` value, so it asserted the right offset for the wrong
reason and the defect never showed.

`format/bbs_3mf.rs` already carries the correct parser, with both directions pinned, and
`threemf.rs` now calls it. The same site's `has_transform` also became Eigen's relative
`isApprox` on the 4x4 matrix (`3mf.cpp:2097`) rather than an element-wise comparison.

Blast radius: `threemf.rs` is reached only for a file `check_3mf_from_prusa` recognises, 4 of
the 457 archives surveyed, 2 of them SuperSlicer — and none of the 56 corpus cases, which are
STLs. Measured: the whole batch leaves all 56 corpus G-code files byte-identical to the
commit before it.

`paint_color` (multi-material painting) is read into `mmu_segmentation_facets` and *not*
refused: nothing consumes it, and the part still slices as the single-material part
OrcaSlicer would produce with one filament configured. It is by far the commonest paint
attribute in the wild — 40.7 M triangles across 95 of 457 archives.

## `ModelInstance::arrange_order` is not in the file

Worth stating because it looks like it should be: `arrange_order` appears nowhere in
`bbs_3mf.cpp`. It is runtime state, set by `Print.cpp:881` (the sequential-print clearance
scan) and by `sort_object_instances_by_model_order(print, init_order=true)`
(`GCode.cpp:2342-2349`), and read back by `GCode.cpp:2345`, `:2357`, `:2361`. What *is* in
the file is `<model_instance>`'s `identify_id` (`model_settings.config`), which becomes
`ModelInstance::loaded_id` and, with `use_loaded_id_for_label`, the `id:` in
`; printing object … id:N` labels — which is why two slices of the same project can label
the same object `id:0` and `id:15`.
