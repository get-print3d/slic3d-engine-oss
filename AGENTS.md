# AGENTS.md — rules for anyone (human or AI) porting code in this repo

## What this repo is

A **direct port** of libslic3r (OrcaSlicer, pinned at `third_party/OrcaSlicer` tag
`v2.3.2` = commit `c724a3f5f5`) from C++ to Rust. You are expected to read the upstream source and translate
it. The result is AGPL-3.0-or-later. Attribution is mandatory, not optional.

## Porting rules

1. **One upstream file, one Rust module.** Module names mirror upstream file names in
   snake_case (`PerimeterGenerator.cpp` -> `perimeter_generator.rs`, `Fill/FillRectilinear.cpp`
   -> `fill/fill_rectilinear.rs`). Start every module with a doc comment naming the upstream
   file(s) and the pinned commit, e.g.
   `//! Port of libslic3r/PerimeterGenerator.{hpp,cpp} (OrcaSlicer v2.3.2).`
2. **Faithful first, idiomatic second.** Preserve algorithms, iteration order, constants,
   epsilons, integer/float types and order of floating-point operations. Matching OrcaSlicer's
   G-code is the goal; a "nicer" algorithm that produces different output is a regression.
   Idiomatic cleanups are welcome only when they provably do not change results.
3. **Coordinates.** `coord_t` is `i64`. Scaled coordinates use the global scaling factor from
   `slic3r_core::libslic3r` (`scale`/`unscale`, default 1e-6). Do not hardcode `1e-6`.
4. **Parallelism.** Where upstream uses `tbb::parallel_for`, use `rayon` and make sure the
   result is order-independent (collect into a pre-sized `Vec`, never push from threads).
5. **No GUI/SLA/arrange/emboss/cut/measure/MMU-painting code.** If a function is only reached
   from those, leave a one-line `// not ported: GUI-only` note and skip it.
6. **Errors.** Upstream exceptions become `Result<_, SlicingError>` (see `libslic3r.rs`).
   Upstream `assert`s become `debug_assert!`.
7. **Tests.** Port the matching Catch2 tests from `third_party/OrcaSlicer/tests/libslic3r`
   and `tests/fff_print` alongside the module. Add golden tests against
   `tests/fixtures/accuracy_validation` where a subsystem's output can be checked in isolation.
8. **Ledger.** Update `docs/LEDGER.md` in the same change: status `todo` / `partial` /
   `ported` / `skipped`, with a note for anything intentionally left out.
9. **Do not touch other people's modules.** `lib.rs` pre-declares every module. Work only in
   the files assigned to you; if you need an API from an unported module, add a minimal
   `todo!()`-free stub in your own module's `mod` scope and flag it in your report.
10. **Build gate.** Before reporting done: `cargo build --workspace`,
    `cargo test -p <your crate>`, `cargo clippy -p <your crate> -- -D warnings`.
11. **Never format the whole package.** `cargo fmt -p <crate>` rewrites *every* file in the
    crate, including files another agent has open and uncommitted. Reverting the collateral
    with `git checkout --` then destroys that agent's work. Run `rustfmt --edition 2021` on
    your own files only. The same applies to `cargo clippy --fix`.
12. **Never revert a file you do not own.** No `git checkout --`, `git restore`, `git stash`
    or `git clean` on another agent's paths, and never `git add -A` / `git add .` — stage
    your own paths explicitly. If a file you do not own is broken, report it; do not fix it.
13. **Do not pass `-j` to cargo.** `.cargo/config.toml` pins the job count so several agents
    can share the machine without exhausting its memory.
14. **Never rewrite history in a shared checkout, and commit by path.** No `git reset`,
    `git commit --amend`, `git rebase` or `git cherry-pick` while other agents share the
    tree: the index is shared too, so undoing your own commit leaves its changes *staged*,
    and the next agent's `git commit` sweeps them into theirs. Commit with explicit paths —
    `git commit -m "..." -- path/a.rs path/b.rs` — which records only those paths whatever
    else is staged. If you committed something wrong, fix it forward with a new commit.
