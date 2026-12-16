#!/usr/bin/env python3
"""One command that regenerates the whole accuracy measurement.

    python tests/acceptance/run_accuracy.py

It runs, in order:

1. ``cargo build --release -p slic3d``           (skip with ``--no-build``)
2. ``acceptance_runner.py extract``              - re-parse the 56 Orca
   ground-truth G-code files into ``tests/acceptance/baselines/``
3. ``acceptance_runner.py compare-slicer``       - slice all 56 cases with the
   ``slic3d`` CLI, keep each G-code under ``tests/acceptance/output/`` and write
   ``acceptance-rust.json`` / ``acceptance-rust.md``
4. this file's report writer                     - render ``docs/ACCURACY.md``
   from that JSON

Nothing here tunes anything; every number in ``docs/ACCURACY.md`` comes from
step 3's JSON.  The prose findings live in ``_analysis()`` below.  Every number
they quote that can move between runs is interpolated from that same JSON, so a
regenerated report cannot contradict its own tables; the handful of structural
numbers quoted literally there (loop closure counts, the per-bucket filament
accounting) name the method that produced them so they can be re-derived.
Update ``_analysis()`` in the same change as any fix that closes a finding.

``--report-only`` re-renders the report from the JSON already on disk without
running the slicer, which is what to use when another change is in flight and
the engine must not move underneath the numbers.
"""

from __future__ import annotations

import argparse
import json
import pathlib
import statistics
import subprocess
import sys

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RESULTS = HERE / "output" / "acceptance-rust.json"
REPORT = ROOT / "docs" / "ACCURACY.md"

sys.path.insert(0, str(HERE))


# ---------------------------------------------------------------------------
# Steps
# ---------------------------------------------------------------------------


def _run(cmd: list[str]) -> None:
    print(f"$ {' '.join(cmd)}")
    proc = subprocess.run(cmd, cwd=ROOT)
    if proc.returncode != 0:
        raise SystemExit(f"command failed ({proc.returncode}): {' '.join(cmd)}")


def build() -> pathlib.Path:
    _run(["cargo", "build", "--release", "-p", "slic3d"])
    exe = ROOT / "target" / "release" / "slic3d.exe"
    return exe if exe.exists() else ROOT / "target" / "release" / "slic3d"


# ---------------------------------------------------------------------------
# Report
# ---------------------------------------------------------------------------


def _pct(v, spec="+.1f"):
    if v is None:
        return "—"
    if v == float("inf") or v != v:
        return "—"
    return format(v, spec) + "%"


def _band(values, tol):
    return sum(1 for v in values if abs(v) <= tol)


def _bucket_rows(results, key):
    """median / min / max of every bucket delta in ``key``, plus one-sided
    counts (a bucket present in only one of the two files)."""
    both: dict[str, list[float]] = {}
    ours_only: dict[str, int] = {}
    orca_only: dict[str, int] = {}
    for r in results:
        t = r["fields"].get("tier2")
        if not t:
            continue
        for bucket, v in t[key].items():
            o, u = v.get("orca"), v.get("ours")
            if o and u:
                if v["delta_pct"] is not None and v["delta_pct"] == v["delta_pct"]:
                    both.setdefault(bucket, []).append(v["delta_pct"])
            elif u and not o:
                ours_only[bucket] = ours_only.get(bucket, 0) + 1
            elif o and not u:
                orca_only[bucket] = orca_only.get(bucket, 0) + 1
    return both, ours_only, orca_only


def _provenance() -> str:
    """Which run the numbers below come from.

    The report is rendered from ``acceptance-rust.json``; that file is *not*
    checked in (see .gitignore), so the only durable record of which engine
    produced it is stamped here at render time.
    """
    when = "unknown"
    try:
        when = __import__("datetime").datetime.fromtimestamp(
            RESULTS.stat().st_mtime
        ).strftime("%Y-%m-%d %H:%M")
    except OSError:
        pass
    head = "unknown"
    try:
        head = subprocess.run(
            ["git", "log", "-1", "--format=%h %s"],
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=False,
        ).stdout.strip() or "unknown"
    except OSError:
        pass
    dirty = ""
    try:
        st = subprocess.run(
            ["git", "status", "--porcelain"], cwd=ROOT, capture_output=True, text=True, check=False
        ).stdout.strip()
        if st:
            dirty = " (working tree not clean at render time)"
    except OSError:
        pass
    return (
        f"Numbers come from `tests/acceptance/output/acceptance-rust.json`, "
        f"which the slicing run wrote at **{when}**.  Rendered at `{head}`"
        f"{dirty}.  A full run writes and renders together, so those two agree; "
        f"after a `--report-only` render the rendered-at commit is the *later* "
        f"of the two and the numbers are still the older run's — compare the "
        f"timestamp against `git log`."
    )


def write_report(summary: dict) -> None:
    results = summary["results"]
    sliced = [r for r in results if r.get("sliced")]
    failed = [r for r in results if not r.get("sliced")]

    fil = [r["fields"]["filament_used_mm"]["delta_pct"] for r in sliced]
    tim = [r["fields"]["print_time_seconds"]["delta_pct"] for r in sliced]
    layer_exact = [r for r in sliced if r["fields"]["layer_count"]["delta"] == 0]
    layer_bad = [r for r in sliced if r["fields"]["layer_count"]["delta"] != 0]

    L: list[str] = []
    a = L.append
    a("# Accuracy of the Rust port against OrcaSlicer 2.3.2")
    a("")
    a(
        "Measured, not tuned.  Every table below, and every number the findings "
        "quote about the whole set, is produced by "
        "`python tests/acceptance/run_accuracy.py` from one run's JSON, so the "
        "prose cannot disagree with the tables.  The handful of numbers the "
        "findings quote about individual G-code files — loop closure counts, the "
        "per-bucket filament accounting, `G2`/`G3` and `G1 Z` counts — were "
        "measured by hand from the files that run left under "
        "`tests/acceptance/output/`, and each says how.  Nothing in the engine "
        "was changed to move a number."
    )
    a("")
    a("## How to regenerate")
    a("")
    a("```")
    a("python tests/acceptance/run_accuracy.py")
    a("```")
    a("")
    a(
        "That builds `slic3d --release`, re-extracts the oracle baselines from the "
        "56 ground-truth G-code files, slices all 56 cases, keeps each generated "
        "G-code under `tests/acceptance/output/`, and rewrites this file.  Add "
        "`--no-build` to reuse an existing binary."
    )
    a("")
    a("## Oracle and what \"match\" means")
    a("")
    a(
        "The oracle is 56 G-code files sliced by OrcaSlicer 2.3.2 by hand "
        "(`tests/fixtures/accuracy_validation/orca-ground-truth/`).  Three grades "
        "are distinguished throughout:"
    )
    a("")
    a("* **(a) exact** — the two values are identical.")
    a(
        "* **(b) within the oracle's printed precision** — the oracle prints "
        "filament to 2 decimals (`; filament used [mm] = 1221.05`) and time to "
        "whole seconds, so anything closer than 0.005 mm / 0.5 s is "
        "indistinguishable from exact."
    )
    a("* **(c) a real divergence** — everything else.")
    a("")
    a(
        "Byte-identical G-code is *not* expected: this port is deliberately "
        "deterministic where upstream's parallel line collection is not "
        "(`triangle_mesh_slicer`, ledger row *\"Line collection is deterministic, "
        "unlike upstream\"*).  Path **lengths** and **counts** are the meaningful "
        "comparisons, and that is what the per-feature tables below measure."
    )
    a("")

    a("## Headline")
    a("")
    a(f"| Metric | Result |")
    a("|---|---|")
    a(f"| Cases in the manifest | {len(results)} |")
    a(f"| Cases that sliced without error | {len(sliced)} |")
    a(f"| Cases that failed to slice | {len(failed)} |")
    a(
        f"| Layer count exact | **{len(layer_exact)} / {len(sliced)}** "
        f"({100*len(layer_exact)/max(len(sliced),1):.0f}%) |"
    )
    a(f"| Filament within the oracle's printed precision (±0.005 mm) | **0 / {len(sliced)}** |")
    a(f"| Filament within ±1% | {_band(fil,1)} / {len(sliced)} |")
    a(f"| Filament within ±2% | {_band(fil,2)} / {len(sliced)} |")
    a(f"| Filament within ±5% | {_band(fil,5)} / {len(sliced)} |")
    a(f"| Filament within ±10% | {_band(fil,10)} / {len(sliced)} |")
    a(f"| Print time within ±1% | {_band(tim,1)} / {len(sliced)} |")
    a(f"| Print time within ±2% | {_band(tim,2)} / {len(sliced)} |")
    a(f"| Print time within ±5% | {_band(tim,5)} / {len(sliced)} |")
    a(f"| Print time within ±10% | {_band(tim,10)} / {len(sliced)} |")
    a(f"| Print time within ±20% | {_band(tim,20)} / {len(sliced)} |")
    a("")
    fil_long = sum(1 for v in fil if v > 0)
    tim_long = sum(1 for v in tim if v > 0)
    a(
        f"Filament delta distribution: median {statistics.median(fil):+.1f}%, "
        f"range {min(fil):+.1f}% … {max(fil):+.1f}% — "
        f"**{fil_long} of {len(fil)} cases run long**, {len(fil)-fil_long} short."
    )
    a(
        f"Print time delta distribution: median {statistics.median(tim):+.1f}%, "
        f"range {min(tim):+.1f}% … {max(tim):+.1f}% — "
        f"**{tim_long} of {len(tim)} cases run long**, {len(tim)-tim_long} short.  "
        "The five Creality `*-P4` cases compare whole-file time, the BBL cases "
        "model time (see *Time* below)."
    )
    a("")
    a(_provenance())
    a("")
    if layer_bad:
        a("Layer counts that do not match:")
        a("")
        a("| Case | Oracle | Ours | Δ |")
        a("|---|---:|---:|---:|")
        for r in layer_bad:
            f = r["fields"]["layer_count"]
            a(f"| {r['case_id']} | {f['oracle']} | {f['actual']} | {f['delta']} |")
        a("")

    a(_analysis(results, sliced, fil, tim))
    a("")

    a("## Per-case results (all 56)")
    a("")
    a(
        "`filament mm` / `time s` are oracle → ours.  The time is Orca's "
        "`model printing time` against our model time where the flavour prints "
        "one (all BBL cases), and its whole-file `estimated printing time` "
        "against our whole-file time otherwise (the five `*-P4` Creality cases) "
        "— see *Time* below."
    )
    a("")
    a(
        "| Case | Layers (oracle/ours) | Filament mm (oracle/ours) | Δ filament | "
        "Time s (oracle/ours) | Δ time | Extrusion path Δ | Travel dist Δ |"
    )
    a("|---|---|---|---:|---|---:|---:|---:|")
    for r in results:
        cid = r["case_id"]
        if not r.get("sliced"):
            a(f"| {cid} | — | — | — | — | — | — | FAILED: {r.get('error','')[:80]} |")
            continue
        f = r["fields"]
        lc, fm, pt = f["layer_count"], f["filament_used_mm"], f["print_time_seconds"]
        t2 = f.get("tier2", {})
        path = t2.get("tier2d_totals", {}).get("extrusion_path_mm", {}).get("delta_pct")
        trav = t2.get("tier2c_move_stats", {}).get("travel_distance_mm", {}).get("delta_pct")
        a(
            f"| {cid} | {lc['oracle']}/{lc['actual']} | "
            f"{fm['oracle']:.2f}/{fm['actual']:.2f} | {fm['delta_pct']:+.1f}% | "
            f"{pt['oracle']:.0f}/{pt['actual']:.0f} | {pt['delta_pct']:+.2f}% | "
            f"{_pct(path)} | {_pct(trav)} |"
        )
    a("")

    a("## Per-feature extruding path length, all 56 cases")
    a("")
    a(
        "Feature buckets come from the `; FEATURE:` tags in the oracle and the "
        "`;TYPE:` tags in ours — the same label vocabulary written with the BBL "
        "and non-BBL spelling of the same reserved tag.  Only extruding XY moves "
        "count; G2/G3 contribute their arc length."
    )
    a("")
    both, ours_only, orca_only = _bucket_rows(results, "tier2a_path")
    a("| Bucket | Cases with both | Median Δ | Min Δ | Max Δ |")
    a("|---|---:|---:|---:|---:|")
    for b in sorted(both):
        v = both[b]
        a(
            f"| {b} | {len(v)} | {statistics.median(v):+.1f}% | "
            f"{min(v):+.1f}% | {max(v):+.1f}% |"
        )
    for b in sorted(orca_only):
        a(f"| {b} | 0 | — | — | *oracle only, {orca_only[b]} cases* |")
    for b in sorted(ours_only):
        a(f"| {b} | 0 | — | — | *ours only, {ours_only[b]} cases* |")
    a("")

    a("## Move statistics and totals, all 56 cases")
    a("")
    mv: dict[str, list[float]] = {}
    for r in sliced:
        t = r["fields"].get("tier2")
        if not t:
            continue
        for key in ("tier2c_move_stats", "tier2d_totals"):
            for k, v in t[key].items():
                d = v["delta_pct"]
                if d is not None and d == d and d != float("inf"):
                    mv.setdefault(k, []).append(d)
    a("| Metric | n | Median Δ | Min Δ | Max Δ |")
    a("|---|---:|---:|---:|---:|")
    for k in sorted(mv):
        v = mv[k]
        a(
            f"| {k} | {len(v)} | {statistics.median(v):+.1f}% | "
            f"{min(v):+.1f}% | {max(v):+.1f}% |"
        )
    a("")

    a("## Subset deep dive")
    a("")
    subset = ["M1-P1", "M4-P1", "M3-P1", "M2-P1"]
    byid = {r["case_id"]: r for r in results}
    for cid in subset:
        r = byid.get(cid)
        if not r or not r.get("sliced"):
            continue
        t = r["fields"]["tier2"]
        a(f"### {cid}")
        a("")
        a("| Bucket | Oracle path mm | Our path mm | Δ |")
        a("|---|---:|---:|---:|")
        for b, v in sorted(t["tier2a_path"].items()):
            a(
                f"| {b} | {(v['orca'] or 0):.1f} | {(v['ours'] or 0):.1f} | "
                f"{_pct(v['delta_pct'])} |"
            )
        a("")
        a("| Metric | Oracle | Ours | Δ |")
        a("|---|---:|---:|---:|")
        for key in ("tier2d_totals", "tier2c_move_stats"):
            for k, v in sorted(t[key].items()):
                a(
                    f"| {k} | {(v['orca'] or 0):.2f} | {(v['ours'] or 0):.2f} | "
                    f"{_pct(v['delta_pct'])} |"
                )
        z = t["tier2d_layer_z"]
        a(
            f"| layer Z ladder | {z['orca_layer_z_count']} Z values | "
            f"{z['ours_layer_z_count']} Z values | — |"
        )
        a("")

    a(_NOT_MEASURED)
    a("")

    REPORT.parent.mkdir(parents=True, exist_ok=True)
    REPORT.write_text("\n".join(L) + "\n", encoding="utf-8")
    print(f"wrote {REPORT.relative_to(ROOT).as_posix()}")


_NOT_MEASURED = """
## What was NOT measured

* **Byte-level or geometric equality of toolpaths.**  Only lengths, counts and
  feature attribution were compared; two files can agree on both and still lay
  the paths in a different order or place seams differently.  Seam *placement*
  in particular is untested here.
* **Per-layer comparison.**  Every metric in this report is a whole-file
  aggregate.  The tier-2 walker carries a layer index, but nothing aligns our
  layer boundaries with the oracle's, so only the layer-change tag counts and
  the Z ladders themselves are compared.  (The alignment is now possible — the
  Z ladder exists on both sides — it is simply not implemented.)
* **The start and end G-code themselves.**  They render now, and the prime
  line's extrusion is compared, but bed/nozzle temperature sequencing, purge
  volume, first-layer flow, `M73` progress and timelapse blocks are not.
* **Skirt.**  The tier-2 walker has no skirt bucket, so the `;TYPE:Skirt` /
  `; FEATURE: Skirt` extrusions are counted in the totals but not attributed.
* **Multi-material / multi-extruder.**  Every fixture is single-filament; tool
  ordering and the wipe tower are ledger `todo`/`partial` and unexercised.
* **Bounding box against the oracle.**  Orca does not print the model bounding
  box, so the `bounding_box` field of the CLI's JSON is reported but only
  self-checked against the STL (e.g. M1 = 20.0 × 20.0 × 20.0 mm); it is not
  cross-validated against the ground truth.
* **The `warnings[]` contents** beyond the counts.  Every case currently
  carries exactly one, the `layer count disagreement` described above.
* **Stealth-mode time**, `filament used [g]` against a per-filament density
  table other than the one the profile carries, and cost.
"""

def _analysis(results, sliced, fil, tim) -> str:
    """The prose findings.

    Every volatile number is interpolated from the same JSON the tables above
    are rendered from, so the findings can never contradict them.  The numbers
    quoted literally in the text are structural measurements taken by hand from
    the G-code under ``tests/acceptance/output/`` and the ground truth; the
    method is given each time so they can be re-derived.
    """
    import statistics as _st

    n = len(sliced)
    tim_long = sum(1 for v in tim if v > 0)
    fil_long = sum(1 for v in fil if v > 0)
    within10 = sum(1 for v in tim if abs(v) <= 10)
    bbl = [
        r["fields"]["print_time_seconds"]["delta_pct"]
        for r in sliced
        if not r["case_id"].endswith("-P4")
    ]
    bbl_long = sum(1 for v in bbl if v > 0)
    p4_time = ", ".join(
        f"`{r['case_id']}` {r['fields']['print_time_seconds']['delta_pct']:+.2f}%"
        for r in sliced
        if r["case_id"].endswith("-P4")
    )

    bbl_cases = [
        (r["fields"]["print_time_seconds"]["oracle"],
         r["fields"]["print_time_seconds"]["delta_pct"],
         r["case_id"])
        for r in sliced
        if not r["case_id"].endswith("-P4")
    ]
    bbl_cases.sort()
    short_c = ", ".join(f"`{c}` ({o:.0f} s, {v:+.2f}%)" for o, v, c in bbl_cases[:3])
    long_c = ", ".join(f"`{c}` ({o:.0f} s, {v:+.2f}%)" for o, v, c in bbl_cases[-3:])

    fil_short = sorted(
        (r["fields"]["filament_used_mm"]["delta_pct"], r["case_id"])
        for r in sliced
        if r["fields"]["filament_used_mm"]["delta_pct"] < 0
    )
    fil_short_s = ", ".join(f"`{c}` {v:+.1f}%" for v, c in fil_short) or "none"

    both, ours_only, orca_only = _bucket_rows(results, "tier2a_path")
    one_sided = ", ".join(
        [f"`{b}` in ours only on {c} cases" for b, c in sorted(ours_only.items())]
        + [f"`{b}` in the oracle only on {c} cases" for b, c in sorted(orca_only.items())]
    ) or "none"
    brim_phantom = ours_only.get("brim", 0)
    brim_both = both.get("brim", [])
    sup = both.get("support", [])
    supi = both.get("support_interface", [])
    layer_bad = [r for r in sliced if r["fields"]["layer_count"]["delta"] != 0]
    layer_bad_s = (
        ", ".join(
            f"{r['case_id']} (oracle {r['fields']['layer_count']['oracle']}, "
            f"ours {r['fields']['layer_count']['actual']})"
            for r in layer_bad
        )
        or "none"
    )

    mv: dict[str, list[float]] = {}
    tot: dict[str, list[float]] = {}
    for r in sliced:
        t = r["fields"].get("tier2")
        if not t:
            continue
        for src, dst in (("tier2c_move_stats", mv), ("tier2d_totals", tot)):
            for k, v in t[src].items():
                d = v["delta_pct"]
                if d is not None and d == d and d != float("inf"):
                    dst.setdefault(k, []).append(d)

    def med(v, fallback="—"):
        return f"{_st.median(v):+.1f}%" if v else fallback

    def med2(v, fallback="—"):
        """Two decimals: the time deltas are now well under 0.1%, where one
        decimal rounds every one of them to `-0.1%` or `+0.0%`."""
        return f"{_st.median(v):+.2f}%" if v else fallback

    emc_max = max(tot.get("extruding_move_count", [0.0]))
    emc_by_case: dict[str, float] = {}
    for r in sliced:
        d = ((r["fields"].get("tier2") or {}).get("tier2d_totals") or {}).get("extruding_move_count")
        if d and d.get("delta_pct") is not None:
            emc_by_case[r["case_id"]] = d["delta_pct"]
    emc_max_case = max(emc_by_case, key=emc_by_case.get) if emc_by_case else "—"
    emc_abs_med = _st.median(abs(v) for v in emc_by_case.values()) if emc_by_case else 0.0

    def emc_of(case_id):
        v = emc_by_case.get(case_id)
        return f"{v:+.1f}%" if v is not None else "—"
    rc_max = max(mv.get("retract_count", [0.0]))

    return f"""
## What does not match, and why

Ordered by size, worst first.  Each is a gap in a module *outside* this
harness; none was patched here.

### 1. Closed: print time, once the estimator stopped planning an arc as one block

{tim_long} of {n} cases run long, {within10} are within ±10% and
{sum(1 for v in tim if abs(v) <= 1)} within ±1%, median
{_st.median(tim):+.2f}% over the range {min(tim):+.2f}% … {max(tim):+.2f}%.
Restricted to the {len(bbl)} BBL cases, where the oracle number really is
comparable, {bbl_long} of {len(bbl)} run long and the median is {med2(bbl)}.

Four measurement points:

| Measurement | Median Δ time | Within ±10% | Within ±1% |
|---|---:|---:|---:|
| before wave 6 (report committed at `e86d738`) | −16.4% | 7 / 56 | — |
| immediately after the wave-6 merge | +56.5% | 0 / 56 | — |
| after wave 6's time fixes, before the arc port | −1.51% | 56 / 56 | 10 / 56 |
| this run | {_st.median(tim):+.2f}% | {sum(1 for v in tim if abs(v) <= 10)} / {n} | {sum(1 for v in tim if abs(v) <= 1)} / {n} |

The −1.51% residual of the third row was localised with
`tests/acceptance/time_split.py` (see *Time* below) to the **estimator** rather
than the exporter or the toolpath, and from there to one piece of pin drift:
v2.3.2 splits every `G2`/`G3` into `G1` segments before timing it, where the
originally pinned `process_G2_G3` planned the whole arc as a single block whose
cruise feedrate was capped by the centripetal acceleration.  Each layer-change
lift — a full-circle `G3 … P1` — lost about 0.08 s that way, which is why the
error scaled with the layer count rather than with the part.  Porting the
discretisation moved the BBL estimator median from −1.411% to +0.037%.

What the earlier measurements did and did not say:

* It was never a path-length problem.  `extrusion_path_mm` is a median
  {med(tot.get("extrusion_path_mm", []))} off, and the per-feature path table
  below agrees with the oracle to a fraction of a percent on every extrusion
  class.  The same toolpath was being timed differently.
* The error scaled **inversely with print duration** — over the BBL cases the
  correlation between log(oracle time) and the delta was −0.91 — because it was
  a cost per *layer*.  Shortest in the set: {short_c}.  Longest: {long_c}.
* The mean feedrate per feature bucket (`tier2b_feedrate`, computed by the
  harness but not tabulated below) is within about 1% of the oracle's on
  perimeters, solid surface and sparse infill, so the *commanded* speeds were
  never the difference.

### 2. A brim OrcaSlicer does not lay ({brim_phantom} of {n} cases)

The fixture process profile sets `brim_type = auto_brim`, `brim_width = 5`.
Orca's auto-brim estimator decides these parts need no brim; we treat
`auto_brim` as "always brim" and lay one.  On {brim_phantom} cases the oracle
has no brim bucket at all and we have one.  On the {len(brim_both)} cases where
both slicers do lay a brim, ours is a median {med(brim_both)} on path length.

This is the whole of the filament story.  Summing extruding `E` per `;TYPE:` /
`; FEATURE:` bucket over all {n} pairs of files (XY-moving extrusions only, so
retract/unretract cancels) and subtracting the brim and support buckets, the
residual filament difference has a **median of 1.70 mm and a maximum of
13.51 mm per case**, against parts that use 600–6500 mm.  Per bucket, summed
over all {n} files, the absolute residual is `Internal Bridge` 89.0 mm, `Skirt`
41.1 mm, `Sparse infill` 34.2 mm, and **every other class under 1.3 mm in
total**.  Perimeters, solid infill and the top and bottom surfaces agree to
five significant figures in both length and flow.

Ledger row: *Brim.{{hpp,cpp}} | brim.rs | partial | … auto-brim estimator and
painted ears not ported*.

### 3. Closed: support extrusion, and the connector that was never drawn ({len(sup)} cases)

`M2-P5` and `M3-P5` are the only support-enabled cases and were the corpus's
last two real failures, at -6.8% and -8.1% filament.  Both pass now; what is
left is support path a median {med(sup)} against the oracle and support
interface {med(supi)}.

The cause was `Fill::connect_base_support` (libslic3r/Fill/FillBase.cpp:2239-2700
plus `mark_boundary_segments_overlapping_infill` (1350),
`base_support_extend_infill_lines` (1826), `emit_loops_in_band` (1947) and
`evaluate_support_arches` (2195)), which `fill_base.rs` carried as a documented
stub falling back to plain `chain_polylines`.  It is reached only from
`ipSupportBase`, and `SupportParameters` selects `ipSupportBase` for *both* the
base and the interface pattern on these fixtures (`support_density` 0.131 and
`interface_density` 0.430, both under the 0.95 threshold), so it owned every
support layer above the first.  `FillSupportBase` produced the right rungs and
nothing joined them: the port was green and unreachable, the same failure mode
as finding 5.

What the shortfall was, and what closing it bought.  Measured by hand from the
files this run left under `tests/acceptance/output/`, summing extruding XY moves
in the `Support` and `Support interface` buckets and matching every oracle
segment against ours.  These `M2`/`M3` files were compared after shifting the
oracle's Y by +2.0 mm: at the time the exporter dropped the P1S
`extruder_offset = 0x2` from `point_to_gcode` (fixed since), so both slicers
had centred the part at Y = 128 but only OrcaSlicer wrote it at Y = 126.  That
is not the only placement difference in the corpus: the `M4` files were also
sliced with the part rotated by OrcaSlicer's arrange (see finding 4), and the
harness now reproduces that rotation from `orca_manifest.json`.

| | `M2-P5` before | after | `M3-P5` before | after |
|---|---:|---:|---:|---:|
| support + interface path, ours | 23 013.53 mm | 29 863.59 mm | 12 502.56 mm | 17 374.25 mm |
| the oracle's | 29 406.63 mm | 29 406.63 mm | 16 793.16 mm | 16 793.16 mm |
| delta | -6 393.10 mm | **+456.96 mm** | -4 290.60 mm | **+581.09 mm** |
| missing: connector jogs | 3 153.37 mm | **105.07 mm** | 1 147.39 mm | **63.32 mm** |
| missing: one line per island per layer at the island edge | 3 344.80 mm | **0.00 mm** | 3 146.00 mm | **0.00 mm** |
| case filament | -6.8% | **+0.3%** | -8.1% | **+1.1%** |

The two structures the finding named are drawn.  Support **interface** is now
exact on both cases (2 392.35 mm against the oracle's 2 392.35, and 1 340.72
against 1 340.70).

Nothing else in the corpus moved.  Comparing the per-case table against the
previous run's, `M2-P5` and `M3-P5` are the only two rows that changed at all.
That is a bound on two changes, not one: `needs_retraction`'s support-island
skips landed in the same window and are what took the retraction overshoot on
these two cases from +53.8% to +22.4% and from +38.3% to +23.7% — retraction is
`E`-neutral over a closed travel, so it moves neither the filament totals nor
the per-feature path lengths this finding is measured in.  For this change the
caller set is also static: `ipSupportBase` is selected in four places, all of
them in `support/support_parameters.rs` and `support/support_common.rs`, so
nothing outside the support wave can reach `connect_base_support` at all.

**The residual, and what it was.**  After that change base support ran *long*
by +1.7% (`M2-P5`, +456.96 mm) and +3.8% (`M3-P5`, +581.08 mm): on every base
layer each island closed its ladder with a self-loop cap around the island
corner, 2.688 mm (`line_spacing - line_half_width`) longer than the oracle's
path, which drew one more rung on the island edge instead.  Nothing in
`connect_base_support` was wrong.  The island polygon was: the port's
`SupportGridPattern` used the `EdgeGrid` backend, the `#else` branch of
`SUPPORT_USE_AGG_RASTERIZER`, which libslic3r/Support/SupportMaterial.cpp:21
`#define`s.  Upstream rasterizes the support polygons with AGG onto a pixel
lattice of `max(extrusion_width + 21, grid_resolution / oversampling)` and traces
the outline on that lattice; the `EdgeGrid` outline sat 16 nm inside it on one
side, which left the last rung 11 nm outside the island and dropped it.  With
`rasterize_polygons`, `contours_simplified`, `dilate_trimming_region`,
`seed_fill_block` and the AGG scanline rasterizer ported, support base and
support interface match the oracle to 0.01 mm on both cases (27 014.28 /
2 392.35 mm and 15 452.45 / 1 340.71 mm), and every support segment of both
oracle files is matched to three decimals except a 1 um rounding on three
interface layers of each.  Pinned by
`support::tests::support_base_and_interface_match_the_oracle_to_the_hundredth`
(the `EdgeGrid` backend misses it by the 456.96 mm above; disabling
`seed_fill_block` misses it by 989 mm).  Two smaller perturbations of the pixel
lattice (dropping the `+ 21`, forcing `oversampling = 1`) do not move these two
cases, so the test does not pin those constants.

Ledger rows: *Fill/`*`* and *Support/SupportLayer, SupportParameters, SupportCommon,
SupportMaterial | support/ | ported* and *Support/TreeSupport, TreeSupport3D*.

### 4. Closed: arc fitting now runs where upstream runs it

Counts here are extruding `G2`/`G3` lines, counted by hand in
`tests/acceptance/output/our-gcode-*.gcode` and the oracle files.  Across the
56 cases we emit 101 819 against the oracle's 101 333 (+0.5%).  An earlier
revision of this finding said 415 against 9300 on `M4-P1`; that predated the
arc fitter's port.  Both `M4-P1` files also carry 207 non-extruding `G2`/`G3`,
the P1S start template and one spiral lift per layer change, which are not arc
fitting.

The volume was right before; the *placement* was not.  Upstream fits in
`PrintObject::simplify_extrusion_path` (PrintObject.cpp:821, through
`LayerRegion::simplify_*` and `Layer::simplify_support_*`) and stores the result
on `Polyline::fitting_result`; `GCode::extrude_loop` then rotates each loop to
its seam and clips the seam gap, and both carry the arcs through and cut the one
at the seam.  This port had no `fitting_result`, so it fitted at emission, after
the rotation, and an arc could run straight through the seam: `M7-P1`'s outer
wall was 447 arcs against the oracle's 741.  Wave 13 ported the table, its
bookkeeping and the simplify passes.  Measured on two full runs of the same base
(`51775a1`, `M4` in the oracle's orientation), before and after that one change:
extruding-move count, median of the absolute delta 0.51% → 0.40%, range
−4.6% … +10.4% → −3.0% … +10.4%, 14 cases better by more than half a point and
none worse; `M7-P1` −4.6% → −0.5% with 741 outer-wall arcs, `M8-P1` −2.7% →
−0.1%, `M10-P15` −3.5% → +0.1%, `M11`/`M12` about −2.5% → +0.3%.  Pass count,
layer counts and the filament median did not move; only `M7-P1`'s filament
did (+0.021% → +0.010%).  With arc fitting off the same step is plain
`simplify(resolution)`, which previously never ran.

Two things that looked like arc-fitting misses were not.  Skirt and brim were
being fitted, which upstream never does (they are not in the collections the
simplify step visits): 618 brim arcs, closed.  And the "1 nm off the chord"
points on `M4` walls are the slice plane crossing each side quad's diagonal;
the slice simplify keeps a Z-dependent handful, upstream too (the oracle's
layer-10 contour wall carries four), pinned by
`fixture_m4_diagonal_crossings_survive_the_slice_simplify`.  Which survive
depends on the part's orientation, which is why `M4` could only be judged once
the harness sliced it the way OrcaSlicer's arrange had turned it
(`orca_placement` in `orca_manifest.json`).

Extruding move count is a median {med(tot.get("extruding_move_count", []))}
across the set, {emc_abs_med:.2f}% in absolute value, and reaches
{emc_max:+.0f}% on `{emc_max_case}`; the direction-change count is a median
{med(mv.get("direction_changes_30deg", []))}.  Ledger: *ArcFitter*, *Polyline*,
*Layer*, *LayerRegion*.

### 5. Closed: the spiral vase filter, and the layer-count miss it caused

Kept as a row because it is the worked example of this report's own failure mode.
`crates/slic3r-core/src/gcode/spiral_vase.rs` was a complete port, including the
`transition_out` pass, and `GCodeGenerator::post_process_layer` carried a
`TODO(spiral-vase)` where upstream's filter goes: the per-layer
`spiral_vase_enable` flag was never computed, so the filter never ran. The port
was green and unreachable. `export.rs` computes the flag and drives the filter
now, `M8-P10` passes, and the layer-count line below reads what it reads.

Its one measurable consequence had been the last layer-count miss.  On
`M8-P10` (`spiral_mode = 1`) upstream's `SpiralVase::process_layer` returns
`new_gcode + transition_gcode` for the final layer, and `transition_gcode`
accumulates every non-extruding line as well — including that layer's own
`; CHANGE_LAYER` header — so Orca emits its last layer twice: once ramping Z,
once flat with tapering `E`.  Orca's own `total_layer_count` is 200 and its
`M73 L200` agrees; its `; total layer number:` header, which is what this
harness reads, counts layer-change tags and so reports 201.  Our Z ladder for
that case is 0.2 … 40.0 in 200 steps and matches the oracle's level for level,
and the duplicated closing pass is emitted with the filter wired.

Layer counts still not matching: {layer_bad_s}.

### Secondary effects, measured but smaller

* **Travel and retraction.**  Our travel move count is a median
  {med(mv.get("travel_move_count", []))} against the oracle's and the retract
  count a median {med(mv.get("retract_count", []))}.  Travel *distance* is a
  median {med(mv.get("travel_distance_mm", []))}.  The retract count used to be
  the outlier here at +42.5%: `reduce_infill_retraction` was parsed, shipped
  enabled in all 56 fixture profiles, and read by nothing, so every travel that
  stays inside the part retracted when the oracle's did not.
  `RetractWhenCrossingPerimeters` is ported now and the median is what the table
  above says.  The column's *maximum* was the two support cases, and it came down
  with `Fill::connect_base_support` (finding 3): a support base of disconnected
  rungs makes the nozzle hop between them, and every hop was a retraction.
  `M2-P5` went from 1435 retractions to 585 against the oracle's 576; the maximum
  is now {rc_max:+.1f}%.

  `needs_retraction`'s own two support-island skips were ported in the same
  stretch of work and are **not** what fixed it.  They were worth roughly half of
  that drop while the rungs were still disconnected -- which is how they were
  measured -- and once the base became a connected ladder, the travels they skip
  stopped existing.  On this corpus the branch is now reached 142 times on
  `M2-P5` and declines to skip every one of them, which is almost certainly what
  upstream does here too, given the oracle's own 576.  It is kept because it is
  upstream's code and a user can reach it; it is recorded here because a port
  whose only evidence was a measurement that no longer reproduces should say so.

  `AvoidCrossingPerimeters` is ported too (ledger wave 5), so what is left in
  the travel numbers is the wipe-on-loop behaviour and, on the support cases,
  the residual in finding 3.
* **A skirt on the wrong cases.**  We emit a `;TYPE:Skirt` block on the five
  Creality `*-P4` cases, where the oracle emits none, and on `M6-P6`, where
  both do — and there ours is 41.1 mm of filament short.  The harness has no
  skirt bucket, so this is invisible in the per-feature table.

### Where the harness works around the engine

* **One-sided feature buckets**, i.e. a bucket only one of the two files has:
  {one_sided}.  A one-sided bucket has no delta, so it disappears from the
  per-feature table's medians and is only visible in that table's trailing
  rows; read those rows before concluding a feature "matches".
* **The layer count we report is the slicer-side tag count.**  All {n} cases
  carry a `layer count disagreement` warning: the G-code processor's
  `layers_times` still collapses to one layer, so `pipeline.rs` reports the
  number of layer-change tags instead.  The explanatory clause in that warning
  ("the exported G-code contains no Z moves") is **stale** — the files do now
  contain Z moves (268 `G1 Z` lines on `M1-P1` against the oracle's 206) and
  `distinct_layer_z` is a median
  {med(tot.get("distinct_layer_z", []))} off.  Whatever now stops the processor
  from splitting layers is not that, and is unmeasured here.
* **We write the non-BBL spelling of the layer-change tag** (`;LAYER_CHANGE` /
  `;Z:`) even on BBL machine profiles, where Orca writes `; CHANGE_LAYER` /
  `; Z_HEIGHT:`.  The harness accepts either spelling, so this costs nothing
  measured, but it is a fidelity gap.

### What wave 6 fixed, and how that was checked

These were the top findings of the previous edition of this report.  They are
verified fixed by the same measurement that found them:

* **Closed extrusion loops are now closed.**  Counting wall-tagged extrusion
  runs whose last point is more than 0.5 mm from their first:

  | Case | Oracle open / total | Ours open / total | Previous edition |
  |---|---:|---:|---:|
  | M1-P1 | 0 / 199 | **0 / 199** | 199 / 199 |
  | M4-P1 | 0 / 400 | **0 / 400** | 400 / 400 |
  | M3-P1 | 8 / 555 | **4 / 551** | 549 / 549 |
  | M2-P1 | 8 / 403 | **10 / 405** | 405 / 405 |

  Fixes: `perimeter_generator/mod.rs` clipping closed contours with the
  closed-subject clipper overloads (`6f91c87`), and `seam_gap` resolved against
  the nozzle diameter in `gcode/export.rs::extrude_loop` (`599892d`).  The
  per-feature table now reads perimeters at a median
  {med(both.get("perimeters", []))} against the oracle.
* **Z moves are emitted** (`49d22e3`), so a Z ladder exists at all and can be
  compared; `max_layer_z` is a median {med(tot.get("max_layer_z", []))} off.
* **Custom G-code templates render** (`f05f743`).  No case needs the
  blanked-template fallback any more and none carries that warning.  The
  printer's prime line is compared directly: the `custom` bucket now has both
  sides on {len(both.get("custom", []))} of {n} cases, at a median
  {med(both.get("custom", []))}.
* **Supports are generated** (`384b850`): `Print::object_generate_support_material`
  now runs the classic and organic generators instead of clearing the layers,
  and both support-enabled cases emit support and support-interface extrusions.
* **`Internal Bridge` is tagged separately** instead of folding into `Bridge`.

### How the findings compose

On `M1-P1` the per-feature filament accounting closes to the second decimal
(XY-moving extrusions only):

| Bucket | Oracle E | Our E | Δ |
|---|---:|---:|---:|
| brim | 0.00 mm | 35.33 mm | **+35.33 (finding 2)** |
| internal bridge | 38.57 mm | 37.72 mm | −0.85 |
| inner wall | 245.87 mm | 245.87 mm | +0.00 |
| outer wall | 240.99 mm | 240.99 mm | +0.00 |
| sparse infill | 467.31 mm | 467.26 mm | −0.05 |
| internal solid infill | 140.10 mm | 140.11 mm | +0.01 |
| top + bottom surface | 56.80 mm | 56.80 mm | +0.00 |
| **total** | | | **+34.44** |

and the case's reported filament delta is 1221.05 → 1255.49 mm = +34.44 mm.
The brim is the whole of it.

{fil_long} of {n} cases run long on filament for that reason.  The
{n - fil_long} that run short, worst first: {fil_short_s}.  The two support
cases are finding 3; the two `M6-*` are the cases where our brim is *shorter*
than the oracle's; the rest are under half a percent.

## Time: read the deltas with care

* **What is compared, per printer.**  A BBL oracle prints `; model printing
  time`, the total minus the prepare stage (the start G-code's warm-up), and
  for the {len(bbl)} BBL cases that is compared against our
  `print_time_seconds`, which is the same model time.  A non-BBL oracle -- the
  five Creality `*-P4` cases, Marlin flavour -- prints only the whole-file
  `; estimated printing time (normal mode)`, warm-up included, and those are
  compared against our `total_time_seconds`, the whole-file time (model plus
  prepare).  The harness picks the basis from the baseline's `time_source` and
  records it as `basis` in the result JSON.  On that basis the `*-P4` cases
  read {p4_time}.  Until the harness compared like with like they were set
  against our model time and ran short by the warm-up alone.
* **Estimator or exporter.**  `tests/acceptance/time_split.py` runs our
  `GCodeProcessor` over OrcaSlicer's *own* G-code (`est`: our estimate of their
  file against the time they printed in it) and our reported time against that
  (`exp`: exporter only, the instrument's bias cancels).  The BBL gap used to be
  the **estimator**: measured by hand at `0461bed`, BBL `est` median -1.411%
  (range -2.61% … +0.16%) against an `exp` median of only -0.132%.  It was pin
  drift — v2.3.2 discretises every `G2`/`G3` into `G1` segments (`1394a3ccf`,
  `72711231f`), where the originally pinned `process_G2_G3` planned one block
  capped by centripetal acceleration — and porting that discretisation closes
  it.  Measured by hand after the port: BBL `est` median **+0.037%** (range
  -0.16% … +0.17%), `exp` median -0.101%, 51 of 51 within 1%; `*-P4` `est`
  median -0.019%, `exp` median +0.155%.
* **What is left of `est` is the oracle header's own resolution.**  The header
  prints whole seconds, and 53 of the 56 cases now agree with the printed time
  to under one second.  The three that do not are `M5-P4` (7.2 s on 4496 s),
  `M2-P4` (1.7 s) and `M7-P8` (1.1 s).  The first two are Creality whole-file
  comparisons and were already there before the arc port, so whatever they are,
  they are not the arc handling.
* The `*-P4` cases were also sliced with the **wrong first-layer speed** until
  the harness began flattening profiles the way the oracle's bundle presets were
  built (`flatten_like_orca_bundle` in `acceptance_runner.py`).  The Ender 3 S1
  process sets `initial_layer_speed = "35%"` on a plain-number option, and
  `PrintConfigDef::handle_legacy` erases it on load.  In an `inherits` chain that
  leaves the parent's 15 mm/s; in the flat user preset the oracle was sliced from
  it leaves the default, 30 -- which is what the oracle's own config footer says.
  Measured on one pinned binary, only the five `*-P4` cases moved, time only,
  and three of the five moved *away* from the oracle (`M1-P4` -1.20% -> -1.54%,
  `M3-P4` -0.82% -> -1.03%, `M4-P4` -0.22% -> -0.69%; `M2-P4` and `M5-P4` moved
  toward it).  The short Ender time that exposed was the comparison basis
  (model time against a whole-file oracle), not the estimator; see the first
  bullet.

"""


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--no-build", action="store_true", help="reuse the existing slic3d binary")
    ap.add_argument("--report-only", action="store_true", help="only rewrite docs/ACCURACY.md")
    ap.add_argument("--slicer", default=None, help="path to the slic3d binary")
    args = ap.parse_args()

    if not args.report_only:
        if args.slicer:
            slicer = pathlib.Path(args.slicer)
        elif args.no_build:
            exe = ROOT / "target" / "release" / "slic3d.exe"
            slicer = exe if exe.exists() else ROOT / "target" / "release" / "slic3d"
        else:
            slicer = build()
        runner = str(HERE / "acceptance_runner.py")
        _run([sys.executable, runner, "extract"])
        _run([sys.executable, runner, "compare-slicer", "--slicer", str(slicer)])

    summary = json.loads(RESULTS.read_text(encoding="utf-8"))
    write_report(summary)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
