# Code the tests run that a slice never does

Five subsystems in this port have been written, unit-tested, reported done and then
found never to execute:

| Subsystem | Why it never ran |
|---|---|
| Both support generators | the pipeline step that called them was a stub |
| `CoolingBuffer`, `SpiralVase` | never wired into the export chain |
| Twelve scarf-seam options | no consumer |
| `FillAdaptive`, Lightning | the caller never built their inputs |
| Pressure advance | emitted only from a structurally unreachable branch |

The shape is always the same: **it compiles, its tests are green, it does not run.**
A unit test cannot catch this, because the test *is* the caller that makes the module
look alive. Pressure advance is the clearest case — its test drove the function
directly, so it never noticed that nothing else does.

`tools/coverage_diff.py` answers it with two coverage sets over one instrumented build:

```
T  = functions executed by `cargo test -p slic3r-core --lib`
P  = functions executed by the real `slic3d` CLI slicing real models
```

`T - P` is that class of defect, almost by definition.

## Running it

```bash
python tools/coverage_diff.py                      # the gated run, ~13 min cold
python tools/coverage_diff.py --report             # add the per-function listing
python tools/coverage_diff.py --reuse --report     # re-analyse the last run, seconds
python tools/coverage_diff.py --quick              # local smoke check, gate relaxed
python tools/coverage_diff.py --with-reachability  # also slice the feature matrix
```

Needs `cargo-llvm-cov` 0.9.1 and the `llvm-tools` component:

```bash
rustup component add llvm-tools-preview
cargo +stable install cargo-llvm-cov --version 0.9.1
```

Measured on a 24-core Windows box: ~10 min for the cold instrumented build, ~110 s for
the 1052 unit tests, ~150 s for the 55 slices (~3 s each; the two arc-fitting cases are
13 s). A warm re-run is about four minutes, and `--reuse` re-analyses the existing
exports in three seconds — which is what you want while classifying a finding.

The run writes `target/coverage-diff/T.json` and `P.json` (raw `llvm-cov export`
output) plus the flattened profiles and emitted G-code of every corpus case under
`target/coverage-diff/profiles/`. That G-code is the first place to look when a case
behaves unexpectedly: `support_snug_interface` was silently producing no support at
all until its model was changed, and only the G-code showed it.

## The corpus matters more than the tool

`tests/fixtures/accuracy_validation` is pinned to the OrcaSlicer ground-truth oracle
and deliberately leaves nearly every feature **off**. Sliced on its own it reports
most of the slicer as dead code. Everything the corpus fails to enable arrives as a
false alarm, so the useful half of this harness is `tools/coverage_corpus.json`: it
reuses the accuracy models and profile chains — never editing them, the `inherits`
chains are flattened in Python — and layers feature overrides on top.

Measured, not asserted: the first run flagged **15** modules as dead in production.
**Nine were the corpus's fault.** Each is now a case, and each case's `why` field
records the condition that gates the module — which is itself the useful artifact:

* `support_style: organic` routes to `tree_support_3d.rs`, and so does `default`
  (`SupportParameters::new` resolves `Default` to `TreeOrganic`). Only
  `tree_slim` / `tree_strong` / `tree_hybrid` reach the BBS node-graph generator in
  `tree_support.rs`. With `default`, 76 of its 84 functions read as dead.
* The fan mover runs only when `fan_speedup_time != 0 || fan_kickstart > 0`.
* The pressure equalizer runs only when `max_volumetric_extrusion_rate_slope > 0`.
* Fifteen infill patterns differ only in which `Fill*` implementation the dispatcher
  picks, so a `sweep:` block expands one case per pattern. The four
  `fuzzy_skin_noise_type` generators are the same shape and get the same treatment.
* A wipe tower needs **two filaments**, and the 56-case accuracy corpus is
  single-extruder throughout. Nothing in it could reach `gcode/wipe_tower.rs`,
  `gcode/wipe_tower2.rs`, `flush_vol_calc.rs` or `flush_vol_predictor.rs` — and
  `gcode/print_extents.rs` needs two filaments *and* priming: its only caller is
  `_do_export`'s `single_extruder_multi_material_priming` branch, which measures the
  print against the priming strip. That is what the corpus's
  `filaments` / `models` / `object_filaments` / `object_positions` / `set` keys exist
  for; the two cases that use them are the oracle invocations in
  `tests/fixtures/wipe_tower/README.md`.

`tests/reachability/matrix.json` is the same problem approached from the other end:
for each feature it carries the overrides that turn it **on** and a G-code signature
proving it ran. Those overrides are exactly what P wants, so `--with-reachability`
consumes that file rather than copying it — every feature the matrix gains becomes a
P case for free. It is **off by default and never gated**, because a baseline that
depended on a file this gate does not own would fail on someone else's commit. The
matrix contributed 23 cases when this page was written, which added **4 functions** to
a P of 4403 — i.e. the two corpora had converged; it carries 45 now, and the delta has
not been re-measured since. **They should be merged**, with
`tools/coverage_corpus.json` contributing what the matrix cannot yet express (loaders,
G-code flavours, nozzle sizes, pattern sweeps, multi-filament runs).

## What is gated

The per-function difference is the **report**. The **gate** is coarser: a source file
with at least one function executed by the tests and **zero** executed by any
production slice. That is the exact shape of all five historic defects, and it is
stable — adding a function to an already-reached module does not move it, so the
checked-in expected state does not churn on every commit. Per-function drift would
fail on every new helper, and a gate that cries wolf gets turned off.

Both halves of the gate are one-sided, so each is relaxed exactly where the corpus in
use cannot answer truthfully:

| Mode | cases | new dead module | baselined module now alive |
|---|---:|---|---|
| default (CI) | 55 | **fail** | **fail** |
| `--quick` (subset of P) | 20 | warn | fail |
| `--with-reachability` (superset of P) | 100 | fail | warn |

`--quick` on the current tree warns about eleven modules the subset simply does not
exercise, which is the honest answer and the reason it does not gate.

`--write-baseline` refuses to run in either of the last two.

The expected state is `tools/coverage_diff_baseline.json`. Every entry carries a
bucket and a written reason:

| Bucket | Meaning |
|---|---|
| `unreachable` | **an open defect.** Ported, tested, and no config reaches it. `why` must name the ticket or the owner. |
| `corpus-gap` | the corpus does not enable the feature. The fix is a case, not an entry — this bucket should stay empty. |
| `not-applicable` | this port cannot reach it at all: multi-region, GUI, SLA, multi-material, project-file input. |
| `error-path` | a failure branch a successful slice never takes. |
| `test-support` | exists for the tests (`Debug` impls, fixture builders). |

Regenerate with `python tools/coverage_diff.py --write-baseline` and review the diff.
A new entry is a claim that something cannot be reached; make the tool prove it first
by trying to write a corpus case that reaches it. Nine of the first fifteen fell to
that test.

### The hole the file-level gate leaves

A *partially* reached module passes. The worked example is `BridgeDetector`: nine
tested methods with no caller anywhere outside its own module — `perimeter_generator`
carries four `TODO(BridgeDetector)` comments where the calls belong — sitting in
`bridge_detector.rs` next to the free function `detect_bridging_direction`, which the
perimeter generator does call. The file therefore looks alive and the gate says
nothing.

`--report` prints a **type-level** section for exactly this: the demangled path minus
its last segment, so `bridge_detector::BridgeDetector` is one row, ranked by how many
tested functions it has. It is reported and deliberately not gated — the set runs to
~150 entries, most of them trait glue and upstream helpers ported for completeness,
and a 150-line expected state nobody can review is worse than no gate at all.

## How it is wrong

Measured on a random sample of 30 rows from the type-level report: **26 were plain
noise** (`Default`/`PartialEq`/`DerefMut` impls, mesh-writer paths, unused clipper
API, monomorphisations of a generic reached through a different instantiation, an
RNG only a `random()` call in custom G-code would reach), **2 were the one known
defect at the time** (both halves of `gcode/post_processor.rs`, since fixed --
a real slice reaches it now), and **2 were genuinely uncertain**. So roughly **87% noise, 7% signal, 7% undecided** at that granularity.

At the gated file granularity the numbers are much better because the list is small
enough to classify exhaustively: 15 raw flags, 9 closed by corpus cases, 5 remaining,
of which 4 were legitimately unreachable and 1 was a real defect. That defect --
`gcode/post_processor.rs` -- is closed. One real defect in fifteen flags looks bad as
a ratio and was an excellent review cost: five rows, each explained once, and the one
that mattered found.

Wave 13 ran the same experiment on its own eight new flags, and the ratio held: **six
closed by corpus cases** (the two wipe-tower generators, `flush_vol_calc`,
`flush_vol_predictor`, `gcode/print_extents`, `perimeter_generator/libnoise`), one
`not-applicable` and one `test-support`. No defect that time -- every one of the six
was live code the single-filament corpus could not reach.

**And then one of those two `not-applicable` rows turned out to be a defect after all.**
`format/threemf.rs`, the PrusaSlicer-family 3MF reader, was baselined because nothing could
route a file to it: its only caller was `Model::read_from_archive`, which had no caller
outside the tests, and the pipeline loaded every model through `Model::read_from_file`, which
sends every `.3mf` to `format/bbs_3mf.rs` exactly as upstream's does. Every word of that was
true, and it is the wrong conclusion. `read_from_archive` is upstream's *project-open* path
and the only one carrying the `check_3mf_from_prusa` fork, and a hosted slicer is handed
projects written by whichever slicer the uploader owns -- so the entry was not debt, it was
25 ported and tested functions that no customer's PrusaSlicer upload could reach. The
pipeline takes the fork now (`pipeline::load_input_model`), the corpus case
`model_3mf_prusa` slices a PrusaSlicer-shaped fixture through it, and the row is gone. The
lesson for the next `not-applicable` claim: "no caller reaches it" is a fact about the
callers, and the question the bucket actually asks is whether that is *right*.

The baseline is 5 rows: four `not-applicable` and one `test-support`.

Sources of noise, largest first:

1. **Test code itself.** Filtered structurally: every `#[cfg(test)]` block is
   brace-matched (skipping braces in comments and string literals) and functions
   inside it are dropped. Free `#[test]` functions outside such a module are dropped
   by name, which is a weaker rule and the reason the filter is not claimed exact.
   The shape that escapes both: a whole file of tests pulled in as
   `#[cfg(test)] mod foo_tests;`, where the attribute is in the *parent* file so the
   brace matcher finds no block, and the name rule wants a path segment `tests` or
   `test_*` rather than `foo_tests`. `print/wipe_tower_tests.rs` is baselined
   `test-support` for exactly that; teaching the loader to read the parent's
   `#[cfg(test)] mod` declarations would close it.
2. **Trait glue.** `Debug` / `Clone` / `PartialEq` / `Default` impls a test invokes
   and a slice does not. The single biggest surviving category.
3. **Upstream API ported for completeness.** `admesh`'s writer half, the unused half
   of the clipper, rotating calipers. Real, uninteresting, and not removable without
   diverging from the upstream file layout the port is committed to.
4. **Features the corpus does not enable.** The big *avoidable* one; see above.
5. **Error and defensive paths.** A test drives them on purpose; a successful slice
   never does.

Two mechanical caveats:

* **Monomorphisation.** `llvm-cov` reports one entry per instantiation of a generic.
  Entries are folded by (file, demangled name) taking the maximum count, so a generic
  reached through any instantiation counts as reached. Instantiations that differ in
  their type arguments still appear as separate rows in the type-level report, which
  is where several of the sampled false positives came from.
* **Demangling.** There is no `rustfilt` in this toolchain, so names are recovered by
  a best-effort v0 scanner. It does not reconstruct generic arguments and renders
  `<T as Trait>::f` flattened to `T::Trait::f`. It is used for display and for folding
  instantiations, never for deciding reachability — that comes from the file path and
  the counts.

## The inverse signal

`P - T` is reported too: functions a real slice executes that **no test touches**.
That is production code with no test at all — a different defect with the same root
cause. It stood at 178 functions when this page was written, concentrated in
`fill/fill_base.rs` (108), `print_config/statics.rs` (15) and
`fill/fill_rectilinear.rs` (6); it is **26** now.

Worth recording what the 108 turned out to be, because the raw number misleads:
they are `llvm-cov` monomorphisations of six default `Fill` trait methods across
~22 concrete fillers, so the real gap was six behaviours, not 108. The pass that
closed them also found two things the count could never have shown --
`Fill::_create_gap_fill` was a no-op whose stated blockers had both landed, and
`LockRegionParam` is computed and discarded — which is the argument for reading
this signal rather than chasing it to zero.

It does not gate. The file-level version is nearly empty (`crates/slic3d/src/main.rs`,
which has no unit tests by design) and the function-level version churns.

## Relationship to the other two gates

Three gates, three questions, and the first two each miss what this one finds:

* `tools/option_audit.py` — *is this option named anywhere outside the config module?*
  It reported `post_process` and `gcode_add_line_number` as **consumed** while
  `gcode/post_processor.rs` was never executed, because that module names them.
  The module runs now, but the blind spot is structural and has since caught a
  second case: the six locked-zag options that `print_config/statics.rs` names and
  `FillLockedZag` never reads.
* `tests/reachability/run_reachability.py` — *did this listed feature leave evidence
  in the G-code?* Precise, and limited to features someone thought to list.
* this — *what runs under test and never in production?* Needs no list, and pays for
  it with the noise rate above.

## In CI

The `coverage-diff` job runs the full corpus with neither `--quick` nor
`--with-reachability`, so both halves of the gate are strict and the result depends
only on files this gate owns. Cost is the instrumented build plus the unit tests;
the slices add about three minutes. It uploads `target/coverage-diff/*.json` as an
artifact so a failure can be analysed with `--reuse` locally.
