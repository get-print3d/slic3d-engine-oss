#!/usr/bin/env python3

"""Orca Slicer acceptance test runner for QUO-116.

Extracts oracle metrics from Orca ground-truth gcode and compares
the `slic3d` CLI's output against them.

This is a NEW acceptance test tier, parallel to Stage 0 (self-referential
regression) and Stage 1 (backend abstraction contracts). It uses an
EXTERNAL oracle (Orca Slicer output) with wider tolerances.

Phases:
    extract:            Parse Orca gcode metadata -> write baselines
    compare-estimator:  Run time estimator on Orca gcode, compare vs oracle
    compare-slicer:     Run Rust slicer on STL, compare vs oracle

Usage:
    # Extract oracle baselines from Orca gcode:
    python acceptance_runner.py extract

    # Compare C++ estimator against oracle:
    python acceptance_runner.py compare-estimator --estimator PATH

    # Compare Rust slicer against oracle (requires slic3d CLI binary (crates/slic3d)):
    python acceptance_runner.py compare-slicer --slicer PATH
"""

from __future__ import annotations

import argparse
import json
import math
import os
import pathlib
import re
import subprocess
import sys
from collections import namedtuple
from datetime import datetime, timezone
from typing import Any, Dict, Iterator, List, Optional, Tuple

ROOT_DIR = pathlib.Path(__file__).resolve().parents[2]
MANIFEST_PATH = pathlib.Path(__file__).resolve().parent / "orca_manifest.json"
BASELINES_DIR = pathlib.Path(__file__).resolve().parent / "baselines"
OUTPUT_DIR = pathlib.Path(__file__).resolve().parent / "output"


# ── Orca gcode metadata parsing ─────────────────────────────────────
# Reuses the same parsing logic from QUO-115's accuracy_runner.py,
# adapted to work standalone without importing that module.


def parse_time_string(s: str) -> float:
    """Parse time strings like '15m 26s', '1h 15m', '9m 9s' to seconds."""
    total = 0.0
    m = re.search(r"(\d+)\s*h", s)
    if m:
        total += int(m.group(1)) * 3600
    m = re.search(r"(\d+)\s*m", s)
    if m:
        total += int(m.group(1)) * 60
    m = re.search(r"(\d+)\s*s", s)
    if m:
        total += int(m.group(1))
    return total


def parse_orca_gcode_metadata(gcode_path: pathlib.Path) -> Dict[str, Any]:
    """Extract metadata from Orca gcode header and footer comments.

    Orca gcode contains structured comments with key metrics:
    - Header: layer count, printing time, filament density
    - Footer: filament used (mm, g, cm3)
    """
    text = gcode_path.read_text(encoding="utf-8", errors="replace")
    metadata: Dict[str, Any] = {}

    # Header: total layer number
    m = re.search(r"; total layer number:\s*(\d+)", text)
    if m:
        metadata["layer_count"] = int(m.group(1))

    # Header: model printing time and total estimated time
    # BBL profiles include both; Creality/generic may omit model time.
    m = re.search(
        r"; model printing time:\s*(.+?);\s*total estimated time:\s*(.+)", text
    )
    if m:
        metadata["model_time_str"] = m.group(1).strip()
        metadata["total_time_str"] = m.group(2).strip()
        metadata["model_time_seconds"] = parse_time_string(m.group(1).strip())
        metadata["total_time_seconds"] = parse_time_string(m.group(2).strip())

    # Marlin / Creality flavour prints no "model printing time"; its footer
    # carries the whole-file estimate instead (which *includes* the start
    # G-code warm-up, so it is not directly comparable with a model-only
    # estimate - see docs/ACCURACY.md).
    if "total_time_seconds" not in metadata:
        m = re.search(
            r"; estimated printing time \(normal mode\)\s*=\s*(.+)", text
        )
        if m:
            metadata["total_time_str"] = m.group(1).strip()
            metadata["total_time_seconds"] = parse_time_string(m.group(1).strip())

    # Fallback: parse total time from filename (for profiles without model time)
    if "total_time_seconds" not in metadata:
        fname = gcode_path.stem
        if "_PLA_" in fname:
            time_part = fname.split("_PLA_")[-1]
            parsed = parse_time_string(time_part)
            if parsed > 0:
                metadata["total_time_seconds"] = parsed
                metadata["total_time_str"] = time_part

    # Header: filament_density
    m = re.search(r"; filament_density:\s*([\d.]+)", text)
    if m:
        metadata["filament_density"] = float(m.group(1))

    # Footer: filament used [mm]
    m = re.search(r"; filament used \[mm\]\s*=\s*([\d.]+)", text)
    if m:
        metadata["filament_used_mm"] = float(m.group(1))

    # Footer: filament used [g]
    m = re.search(r"; filament used \[g\]\s*=\s*([\d.]+)", text)
    if m:
        metadata["filament_used_g"] = float(m.group(1))

    # Footer: filament used [cm3]
    m = re.search(r"; filament used \[cm3\]\s*=\s*([\d.]+)", text)
    if m:
        metadata["filament_used_cm3"] = float(m.group(1))

    return metadata


# ── Manifest loading ─────────────────────────────────────────────────


def load_manifest() -> Dict[str, Any]:
    """Load the acceptance manifest."""
    with open(MANIFEST_PATH, encoding="utf-8") as f:
        return json.load(f)


def resolve_path(rel_path: str) -> pathlib.Path:
    """Resolve a manifest-relative path to an absolute path."""
    return ROOT_DIR / rel_path


# ── Baseline normalization ───────────────────────────────────────────


def normalize_oracle_metrics(
    case_id: str, metadata: Dict[str, Any]
) -> Dict[str, Any]:
    """Normalize Orca metadata into the baseline schema.

    Uses model_time_seconds (excludes startup/warmup) when available,
    falls back to total_time_seconds otherwise.

    Schema matches Stage 0 normalized output for compatibility with
    differential comparison tooling.
    """
    # Prefer model printing time over total time (QUO-115 finding:
    # total time includes startup/purge that the estimator doesn't model)
    print_time = metadata.get("model_time_seconds")
    time_source = "model_time"
    if print_time is None:
        print_time = metadata.get("total_time_seconds", 0)
        time_source = "total_time"

    return {
        "case_id": case_id,
        "oracle_type": "external",
        "oracle_source": "OrcaSlicer",
        "time_source": time_source,
        "print_time_seconds": print_time,
        "filament_used_mm": metadata.get("filament_used_mm"),
        "filament_used_g": metadata.get("filament_used_g"),
        "filament_used_cm3": metadata.get("filament_used_cm3"),
        "filament_density": metadata.get("filament_density"),
        "layer_count": metadata.get("layer_count"),
    }


# ── Extract phase ────────────────────────────────────────────────────


def run_extract(manifest: Dict[str, Any]) -> int:
    """Parse all Orca gcode files and write normalized baselines."""
    BASELINES_DIR.mkdir(parents=True, exist_ok=True)

    cases = manifest["cases"]
    success_count = 0
    error_count = 0

    print(f"Extracting oracle baselines from {len(cases)} Orca gcode files...\n")

    for case in cases:
        case_id = case["id"]
        gcode_path = resolve_path(case["orca_gcode"])

        if not gcode_path.exists():
            print(f"  ERROR: {case_id}: gcode not found: {gcode_path}")
            error_count += 1
            continue

        metadata = parse_orca_gcode_metadata(gcode_path)
        normalized = normalize_oracle_metrics(case_id, metadata)

        # Write baseline
        baseline_path = BASELINES_DIR / f"{case_id}.normalized.json"
        with open(baseline_path, "w", encoding="utf-8") as f:
            json.dump(normalized, f, indent=2, sort_keys=True)
            f.write("\n")

        time_src = normalized["time_source"]
        time_val = normalized["print_time_seconds"]
        filament = normalized.get("filament_used_mm", "N/A")
        layers = normalized.get("layer_count", "N/A")

        print(
            f"  {case_id}: time={time_val:.0f}s ({time_src}), "
            f"filament={filament}mm, layers={layers}"
        )
        success_count += 1

    print(f"\nExtracted {success_count}/{len(cases)} baselines to {BASELINES_DIR}")
    if error_count > 0:
        print(f"  {error_count} errors")
        return 1
    return 0


# ── Comparison helpers ───────────────────────────────────────────────


def pct_diff(expected: float, actual: float) -> float:
    """Calculate percentage difference: (actual - expected) / expected."""
    if expected == 0:
        return 0.0 if actual == 0 else float("inf")
    return (actual - expected) / expected


def check_tolerance(
    field: str,
    expected: float,
    actual: float,
    tolerance_policy: Dict[str, Any],
) -> Tuple[bool, float]:
    """Check if a value is within the tolerance for a given field.

    Returns (passed, delta) where delta is the relative or absolute diff.
    """
    policy = tolerance_policy.get(field, {})
    rel_tol = policy.get("relative")
    abs_tol = policy.get("absolute")

    if rel_tol is not None:
        delta = pct_diff(expected, actual)
        passed = abs(delta) <= rel_tol
        return passed, delta
    elif abs_tol is not None:
        delta = abs(actual - expected)
        passed = delta <= abs_tol
        return passed, delta
    else:
        # No tolerance defined, always pass
        return True, 0.0


# ─────────────────────────────────────────────────────────────────────
# QUO-188: Tier 2 oracle helpers (black-box gcode walkers)
#
# The Rust tests that produce these metrics are `#[ignore]`-marked
# and live outside the compare-slicer flow, so none of their signal
# reaches the `acceptance-rust.md` job summary. Porting the walkers
# here lets the Python runner compute the same per-bucket / per-layer
# deltas during compare-slicer and emit them in the markdown table.
#
# Duplication with Rust is acceptable per the QUO-188 out-of-scope
# note: both sets share the same small fixture corpus, so drift is
# bounded, and the Rust tests stay authoritative for local Rust-dev
# triage.
# ─────────────────────────────────────────────────────────────────────

# Canonical feature buckets: keys are the labels Orca + our slicer
# emit in `; FEATURE: <label>` markers; values are the bucket name
# the Tier 2 tables group rows by.
_FEATURE_BUCKET_MAP = {
    "Perimeters": "perimeters",
    "Outer wall": "perimeters",
    "Inner wall": "perimeters",
    "Overhang wall": "perimeters",
    "Solid surface": "solid_surface",
    "Bottom surface": "solid_surface",
    "Top surface": "solid_surface",
    "Internal solid infill": "solid_surface",
    "Bridge": "solid_surface",
    "Internal Bridge": "solid_surface",
    "Sparse infill": "sparse_infill",
    "Gap infill": "gap_infill",
    "Support": "support",
    "Support interface": "support_interface",
    "Brim": "brim",
    "Skirt": "brim",
    "Custom": "custom",
}

# Move tuple yielded by `_walk_moves`. Fields mirror what the Rust
# helpers compute on-the-fly — one parse pass, many metric reductions.
_Move = namedtuple(
    "_Move",
    [
        "layer",
        "feature",  # bucket name, not raw label
        "cmd",
        "x",
        "y",
        "new_x",
        "new_y",
        "has_xy",
        "e_delta",
        "i_off",
        "j_off",
        "f",  # None if this line didn't specify F; otherwise the raw F value
    ],
)


def _canonical_feature_bucket(raw: str) -> str:
    """Coerce a raw `; FEATURE:` label into a bucket. Unknown / future
    labels (e.g. Orca schema additions) resolve to ``"other"`` so we
    never crash on fixture drift."""
    return _FEATURE_BUCKET_MAP.get(raw.strip(), "other")


def _try_float(s: str) -> Optional[float]:
    try:
        return float(s)
    except ValueError:
        return None


def _walk_moves(gcode: str) -> Iterator[_Move]:
    """Yield a `_Move` for every G0/G1/G2/G3 line, carrying the
    layer + feature context, XY delta, E delta, and any F update.

    Handles `M82` / `M83` (extruder mode), `G92` (axis reset), and
    `;LAYER_CHANGE` / `; FEATURE:` comment markers. Mirrors the Rust
    per-layer helpers' parsing contract exactly — a line counts as
    a move iff it starts with one of the four G-code commands; a
    line counts as extruding iff it has X or Y motion **and** a
    positive E delta.
    """
    layer = 0
    feature = "startup"
    last_e = 0.0
    absolute_e = True
    x = 0.0
    y = 0.0

    for line in gcode.splitlines():
        s = line.lstrip()
        if s.startswith(";LAYER_CHANGE"):
            layer += 1
            continue
        if s.startswith("; FEATURE:"):
            feature = _canonical_feature_bucket(s[len("; FEATURE:"):])
            continue
        # Our exporter emits the non-BBL spelling of the same reserved tag.
        # Same label vocabulary, different prefix - bucket them identically so
        # per-feature path lengths are comparable across the two files.
        if s.startswith(";TYPE:"):
            feature = _canonical_feature_bucket(s[len(";TYPE:"):])
            continue
        if s.startswith("M82"):
            absolute_e = True
            continue
        if s.startswith("M83"):
            absolute_e = False
            continue
        if s.startswith("G92"):
            for tok in s.split()[1:]:
                v = _try_float(tok[1:])
                if v is None:
                    continue
                if tok[:1] == "E":
                    last_e = v
                elif tok[:1] == "X":
                    x = v
                elif tok[:1] == "Y":
                    y = v
            continue

        parts = s.split()
        if not parts:
            continue
        cmd = parts[0]
        if cmd not in ("G0", "G1", "G2", "G3"):
            continue

        new_x, new_y = x, y
        e_val: Optional[float] = None
        has_xy = False
        i_off = 0.0
        j_off = 0.0
        f_val: Optional[float] = None
        for tok in parts[1:]:
            v = _try_float(tok[1:])
            if v is None:
                continue
            k = tok[:1]
            if k == "X":
                new_x = v
                has_xy = True
            elif k == "Y":
                new_y = v
                has_xy = True
            elif k == "E":
                e_val = v
            elif k == "I":
                i_off = v
            elif k == "J":
                j_off = v
            elif k == "F":
                f_val = v

        e_delta = 0.0
        if e_val is not None:
            if absolute_e:
                e_delta = e_val - last_e
                last_e = e_val
            else:
                e_delta = e_val
                last_e += e_val

        yield _Move(
            layer=layer,
            feature=feature,
            cmd=cmd,
            x=x,
            y=y,
            new_x=new_x,
            new_y=new_y,
            has_xy=has_xy,
            e_delta=e_delta,
            i_off=i_off,
            j_off=j_off,
            f=f_val,
        )

        x, y = new_x, new_y


def _arc_length(
    sx: float, sy: float, ex: float, ey: float, i_off: float, j_off: float, clockwise: bool
) -> float:
    """G2/G3 arc length in XY. Returns 0 when the center offset is
    degenerate. Matches the Rust `arc_length` helper so Orca's
    arc-fitted gcode (e.g. M4-P1 with ~9k arcs) measures the same
    per-feature path length on both sides."""
    radius = math.hypot(i_off, j_off)
    if radius < 1e-9:
        return 0.0
    cx = sx + i_off
    cy = sy + j_off
    start_angle = math.atan2(-j_off, -i_off)
    end_angle = math.atan2(ey - cy, ex - cx)
    sweep = end_angle - start_angle
    two_pi = 2 * math.pi
    if clockwise:
        if sweep > 0:
            sweep -= two_pi
    else:
        if sweep < 0:
            sweep += two_pi
    return radius * abs(sweep)


def _segment_length(m: _Move) -> float:
    """Straight-line distance for G0/G1 or arc length for G2/G3."""
    if m.cmd in ("G2", "G3"):
        return _arc_length(m.x, m.y, m.new_x, m.new_y, m.i_off, m.j_off, m.cmd == "G2")
    return math.hypot(m.new_x - m.x, m.new_y - m.y)


# ── Tier 2a helpers: per-feature XY path length ────────────────────

def tier2a_per_bucket_path(gcode: str) -> Dict[str, float]:
    """Total XY path length walked while extruding, summed across
    layers and grouped by canonical feature bucket. Returns
    `{bucket: mm}` with entries only for buckets that have any
    extruding moves in this gcode."""
    totals: Dict[str, float] = {}
    for m in _walk_moves(gcode):
        if m.e_delta > 0 and m.has_xy:
            totals[m.feature] = totals.get(m.feature, 0.0) + _segment_length(m)
    return totals


# ── Tier 2b helpers: per-feature mean feed rate ────────────────────

def tier2b_per_bucket_mean_feedrate(gcode: str) -> Dict[str, float]:
    """Arithmetic mean of the sticky `F` (mm/min) over every
    extruding move, grouped by canonical feature bucket. Returns
    `{bucket: mean_f}` with entries only for buckets with at least
    one extruding move in this gcode."""
    sums: Dict[str, float] = {}
    counts: Dict[str, int] = {}
    current_f = 0.0
    for m in _walk_moves(gcode):
        if m.f is not None:
            current_f = m.f
        if m.e_delta > 0 and m.has_xy and current_f > 0:
            sums[m.feature] = sums.get(m.feature, 0.0) + current_f
            counts[m.feature] = counts.get(m.feature, 0) + 1
    return {
        bucket: sums[bucket] / counts[bucket]
        for bucket in sums
        if counts.get(bucket, 0) > 0
    }


# ── Tier 2c helpers: per-layer move statistics ─────────────────────

def tier2c_move_stats(gcode: str, direction_threshold_deg: float = 30.0) -> Dict[str, float]:
    """Aggregate move-statistics totals across all layers:
    ``travel_distance_mm``, ``retract_count``, ``extruding_move_count``,
    ``travel_move_count``, ``direction_changes_count``. Mirrors what
    the Rust ``per_layer_move_stats_match_orca_within_tolerance`` test
    asserts, flattened from per-layer to per-case (matches the
    `acceptance-rust.md` per-case-row granularity)."""
    travel_distance = 0.0
    retract_count = 0
    extruding_count = 0
    travel_count = 0
    direction_changes = 0

    cos_threshold = math.cos(math.radians(direction_threshold_deg))
    prev_dir: Optional[Tuple[float, float]] = None

    for m in _walk_moves(gcode):
        # Retractions: pure-E negative moves (no XY) on G0/G1
        if not m.has_xy and m.e_delta < 0 and m.cmd in ("G0", "G1"):
            retract_count += 1

        if not m.has_xy:
            continue

        if m.e_delta > 0:
            extruding_count += 1
        else:
            travel_count += 1
            travel_distance += _segment_length(m)

        # Direction-change count uses chord direction for G2/G3.
        dx = m.new_x - m.x
        dy = m.new_y - m.y
        length = math.hypot(dx, dy)
        if length > 1e-9:
            cur_dir = (dx / length, dy / length)
            if prev_dir is not None:
                dot = max(-1.0, min(1.0, prev_dir[0] * cur_dir[0] + prev_dir[1] * cur_dir[1]))
                if dot < cos_threshold:
                    direction_changes += 1
            prev_dir = cur_dir

    return {
        "travel_distance_mm": travel_distance,
        "retract_count": float(retract_count),
        "extruding_move_count": float(extruding_count),
        "travel_move_count": float(travel_count),
        "direction_changes_30deg": float(direction_changes),
    }


# -- Tier 2d helpers: layer Z ladder and whole-file extrusion totals ---


def tier2d_layer_zs(gcode: str) -> List[float]:
    """The Z ladder actually written to the file: the Z in force at the first
    extruding move of each ``;LAYER_CHANGE`` / ``; CHANGE_LAYER`` block.

    A slicer that never emits a Z move produces ``[]`` here even though the
    file is full of layer-change tags - which is exactly the failure this
    metric exists to make visible."""
    zs: List[float] = []
    z = None
    pending = False
    seen_any_move_this_layer = False
    for line in gcode.splitlines():
        t = line.lstrip()
        if t.startswith(";LAYER_CHANGE") or t.startswith("; CHANGE_LAYER"):
            pending = True
            seen_any_move_this_layer = False
            continue
        parts = t.split()
        if not parts:
            continue
        if parts[0] not in ("G0", "G1", "G2", "G3"):
            continue
        for tok in parts[1:]:
            if tok[:1] == "Z":
                v = _try_float(tok[1:])
                if v is not None:
                    z = v
        has_e = any(tok[:1] == "E" for tok in parts[1:])
        has_xy = any(tok[:1] in ("X", "Y") for tok in parts[1:])
        if pending and has_e and has_xy and not seen_any_move_this_layer:
            seen_any_move_this_layer = True
            pending = False
            if z is not None:
                zs.append(z)
    return zs


def tier2d_totals(gcode: str) -> Dict[str, float]:
    """Whole-file extrusion totals, independent of feature tagging:
    total extruding XY path length, extruding move count, total positive E,
    total travel distance and the layer-change tag count."""
    path = 0.0
    count = 0
    e_total = 0.0
    for m in _walk_moves(gcode):
        if m.e_delta > 0 and m.has_xy:
            path += _segment_length(m)
            count += 1
            e_total += m.e_delta
    layer_tags = sum(
        1
        for line in gcode.splitlines()
        if line.lstrip().startswith((";LAYER_CHANGE", "; CHANGE_LAYER"))
    )
    zs = tier2d_layer_zs(gcode)
    return {
        "extrusion_path_mm": path,
        "extruding_move_count": float(count),
        "extruded_e_mm": e_total,
        "layer_change_tags": float(layer_tags),
        "distinct_layer_z": float(len(set(round(z, 4) for z in zs))),
        "max_layer_z": max(zs) if zs else 0.0,
    }


def compute_tier2_deltas(orca_gcode: str, our_gcode: str) -> Dict[str, Dict[str, Any]]:
    """Run all three Tier 2 metric suites on both gcodes and return
    a nested dict the markdown renderer consumes directly.
    Structure:

    ```python
    {
        "tier2a_path": {bucket: {"orca": mm, "ours": mm, "delta_pct": %}},
        "tier2b_feedrate": {bucket: {"orca": mm/min, "ours": mm/min, "delta_pct": %}},
        "tier2c_move_stats": {metric: {"orca": n, "ours": n, "delta_pct": %}},
    }
    ```

    `delta_pct` is `None` when Orca's side of the bucket has no
    signal to compare against (e.g. gap fill on a cube); the
    renderer shows a neutral `—` cell rather than `+0.0%`.
    """

    def _delta(orca: Optional[float], ours: Optional[float]) -> Optional[float]:
        if orca is None or ours is None:
            return None
        if orca == 0.0:
            return None if ours == 0.0 else float("inf")
        return (ours - orca) / orca * 100.0

    def _bucket_table(
        orca_values: Dict[str, float], ours_values: Dict[str, float]
    ) -> Dict[str, Dict[str, Any]]:
        table: Dict[str, Dict[str, Any]] = {}
        all_keys = set(orca_values) | set(ours_values)
        for key in all_keys:
            orca = orca_values.get(key)
            ours = ours_values.get(key)
            table[key] = {"orca": orca, "ours": ours, "delta_pct": _delta(orca, ours)}
        return table

    orca_path = tier2a_per_bucket_path(orca_gcode)
    ours_path = tier2a_per_bucket_path(our_gcode)
    orca_feed = tier2b_per_bucket_mean_feedrate(orca_gcode)
    ours_feed = tier2b_per_bucket_mean_feedrate(our_gcode)
    orca_moves = tier2c_move_stats(orca_gcode)
    ours_moves = tier2c_move_stats(our_gcode)
    orca_totals = tier2d_totals(orca_gcode)
    ours_totals = tier2d_totals(our_gcode)

    orca_zs = tier2d_layer_zs(orca_gcode)
    ours_zs = tier2d_layer_zs(our_gcode)
    z_compared = min(len(orca_zs), len(ours_zs))
    z_mismatch = sum(
        1 for a, b in zip(orca_zs, ours_zs) if abs(a - b) > 1e-4
    )
    z_max_abs = max(
        (abs(a - b) for a, b in zip(orca_zs, ours_zs)), default=0.0
    )

    return {
        "tier2a_path": _bucket_table(orca_path, ours_path),
        "tier2b_feedrate": _bucket_table(orca_feed, ours_feed),
        "tier2c_move_stats": _bucket_table(orca_moves, ours_moves),
        "tier2d_totals": _bucket_table(orca_totals, ours_totals),
        "tier2d_layer_z": {
            "orca_layer_z_count": len(orca_zs),
            "ours_layer_z_count": len(ours_zs),
            "compared": z_compared,
            "mismatched_beyond_0.1um": z_mismatch,
            "max_abs_delta_mm": z_max_abs,
        },
    }


# ── Compare-estimator phase ─────────────────────────────────────────


def run_time_estimator(
    estimator_binary: str,
    gcode_path: pathlib.Path,
    machine_profile: Optional[pathlib.Path] = None,
    filament_profile: Optional[pathlib.Path] = None,
    backend: Optional[str] = None,
) -> Optional[Dict[str, Any]]:
    """Run slic3d-time-estimator on a gcode file and return JSON output."""
    cmd = [estimator_binary, "--gcode", str(gcode_path), "--json"]
    if machine_profile:
        cmd.extend(["--machine", str(machine_profile)])
    if filament_profile:
        cmd.extend(["--filament", str(filament_profile)])

    env = os.environ.copy()
    if backend:
        env["SLIC3D_BACKEND"] = backend

    try:
        result = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=120,
            env=env,
        )
        if result.returncode != 0:
            print(f"    estimator exited {result.returncode}: {result.stderr[:200]}")
            return None

        return json.loads(result.stdout)
    except subprocess.TimeoutExpired:
        print("    estimator timed out (120s)")
        return None
    except json.JSONDecodeError as e:
        print(f"    invalid JSON from estimator: {e}")
        return None
    except FileNotFoundError:
        print(f"    estimator binary not found: {estimator_binary}")
        return None


def run_compare_estimator(
    manifest: Dict[str, Any],
    estimator_binary: str,
    backend: Optional[str] = None,
) -> int:
    """Compare time estimator output against Orca oracle baselines."""
    tolerance_policy = manifest["tolerance_policy"]
    cases = manifest["cases"]
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    results: List[Dict[str, Any]] = []
    pass_count = 0
    fail_count = 0
    skip_count = 0

    backend_label = backend or "native"
    print(
        f"Comparing {backend_label} estimator against Orca oracle "
        f"({len(cases)} cases)...\n"
    )

    for case in cases:
        case_id = case["id"]
        gcode_path = resolve_path(case["orca_gcode"])
        baseline_path = resolve_path(case["baseline"])

        if not baseline_path.exists():
            print(f"  SKIP {case_id}: no baseline (run 'extract' first)")
            skip_count += 1
            continue

        with open(baseline_path, encoding="utf-8") as f:
            baseline = json.load(f)

        # Run estimator on the Orca gcode
        estimator_output = run_time_estimator(
            estimator_binary, gcode_path, backend=backend
        )
        if estimator_output is None:
            print(f"  SKIP {case_id}: estimator failed")
            skip_count += 1
            continue

        # Compare fields
        case_passed = True
        case_results: Dict[str, Any] = {"case_id": case_id, "fields": {}}

        # Print time comparison
        oracle_time = baseline.get("print_time_seconds")
        est_time = estimator_output.get("print_time_seconds")
        if oracle_time is not None and est_time is not None:
            passed, delta = check_tolerance(
                "print_time_seconds", oracle_time, est_time, tolerance_policy
            )
            case_results["fields"]["print_time_seconds"] = {
                "oracle": oracle_time,
                "actual": est_time,
                "delta_pct": delta * 100,
                "passed": passed,
            }
            if not passed:
                case_passed = False

        # Filament mm comparison (estimator returns this)
        oracle_fil_mm = baseline.get("filament_used_mm")
        est_fil_mm = estimator_output.get("filament_used_mm")
        if oracle_fil_mm is not None and est_fil_mm is not None:
            passed, delta = check_tolerance(
                "filament_used_mm", oracle_fil_mm, est_fil_mm, tolerance_policy
            )
            case_results["fields"]["filament_used_mm"] = {
                "oracle": oracle_fil_mm,
                "actual": est_fil_mm,
                "delta_pct": delta * 100,
                "passed": passed,
            }
            if not passed:
                case_passed = False

        # Layer count comparison
        oracle_layers = baseline.get("layer_count")
        est_layers = estimator_output.get("layer_count")
        if oracle_layers is not None and est_layers is not None:
            passed, delta = check_tolerance(
                "layer_count", oracle_layers, est_layers, tolerance_policy
            )
            case_results["fields"]["layer_count"] = {
                "oracle": oracle_layers,
                "actual": est_layers,
                "delta": abs(oracle_layers - est_layers),
                "passed": passed,
            }
            if not passed:
                case_passed = False

        case_results["passed"] = case_passed
        results.append(case_results)

        if case_passed:
            pass_count += 1
        else:
            fail_count += 1

        # Format output line
        status = "PASS" if case_passed else "FAIL"
        time_info = case_results["fields"].get("print_time_seconds", {})
        time_delta = time_info.get("delta_pct", 0)
        print(f"  {status} {case_id}: time={time_delta:+.1f}%")

    # Write results
    results_path = OUTPUT_DIR / f"acceptance-{backend_label}.json"
    summary = {
        "backend": backend_label,
        "tolerance_policy": tolerance_policy,
        "pass_count": pass_count,
        "fail_count": fail_count,
        "skip_count": skip_count,
        "total": len(cases),
        "results": results,
    }
    with open(results_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
        f.write("\n")

    md_path = OUTPUT_DIR / f"acceptance-{backend_label}.md"
    write_markdown_report(summary, manifest, md_path)

    print(f"\n{'=' * 60}")
    print(f"Results: {pass_count} passed, {fail_count} failed, {skip_count} skipped")
    print(f"JSON:    {results_path}")
    print(f"Report:  {md_path}")

    # Return 0 even if tests fail -- this runner is informational.
    # CI decides whether to gate on results.
    return 0


# ── Compare-slicer phase ─────────────────────────────────────────────


def run_rust_slicer(
    slicer_binary: str,
    stl_path: pathlib.Path,
    process_profile: pathlib.Path,
    machine_profile: pathlib.Path,
    filament_profile: pathlib.Path,
    output_path: Optional[pathlib.Path] = None,
    project_overrides: Optional[Dict[str, str]] = None,
) -> Dict[str, Any]:
    """Invoke the `slic3d` CLI (crates/slic3d) and return its result JSON.

    The CLI contract:
    ``slic3d --stl M --machine P --process S --filament F --json-output R [--output G]``.
    When ``output_path`` is supplied, the slicer persists its generated
    gcode there so the Tier 2 walkers can run over our gcode after the
    slice completes.

    ``project_overrides`` (the case's manifest block, see
    ``tools/project_overrides.py``) become ``--set key=value``: the project
    state the oracle's GUI session held on top of its three presets.

    Always returns a dict.  A slice that fails is a *result*, not a skip:
    ``{"success": False, "error": ...}`` so the caller records why and keeps
    going through the remaining cases.
    """
    import tempfile

    with tempfile.TemporaryDirectory(prefix="slic3d-accept-") as tmp:
        result_json = pathlib.Path(tmp) / "result.json"
        cmd = [
            slicer_binary,
            "--stl", str(stl_path),
            "--machine", str(machine_profile),
            "--process", str(process_profile),
            "--filament", str(filament_profile),
            "--json-output", str(result_json),
        ]
        if output_path is not None:
            cmd += ["--output", str(output_path)]
        for key, value in (project_overrides or {}).items():
            cmd += ["--set", f"{key}={value}"]

        try:
            proc = subprocess.run(cmd, capture_output=True, text=True, timeout=900)
            if not result_json.exists():
                tail = (proc.stderr or proc.stdout or "").strip()[-400:]
                return {
                    "success": False,
                    "error": f"no result JSON (exit {proc.returncode}): {tail}",
                }
            response = json.loads(result_json.read_text(encoding="utf-8"))
        except subprocess.TimeoutExpired:
            return {"success": False, "error": "slicer timed out (900s)"}
        except json.JSONDecodeError as e:
            return {"success": False, "error": f"invalid JSON from slicer: {e}"}
        except FileNotFoundError:
            return {"success": False, "error": f"slicer binary not found: {slicer_binary}"}

    return response


def place_model_like_orca(model_id: str, model_entry: Dict[str, Any], stl_path: pathlib.Path) -> pathlib.Path:
    """Apply a model's ``orca_placement`` before slicing, and return the STL to slice.

    OrcaSlicer does not slice a bare STL where it lies: on import it arranges
    the object, and with ``allow_rotations`` on (the default, GUI and CLI alike)
    ``arrangement::_arrange`` first turns every item to its minimum-area
    bounding-box rotation (Arrange.cpp:995-1000, libnest2d
    ``minAreaBoundingBox(...).angleToX()``). The corpus was captured by hand in
    the GUI, and whether a model went through that arrange is a property of
    the capture, so it is recorded per model from the evidence, not assumed:
    only ``M4`` (the 48-gon tube) is rotated in its corpus files, by -48.749985
    degrees about its bounding-box centre. The angle is read from the
    build-item transform of a 3MF the 2.3.2 CLI exported for the same STL
    (``--export-3mf``), and that CLI slice reproduces the corpus file's walls,
    seams and time (21m41s). The CLI would also turn ``M7``, ``M8`` and
    ``M10``, but their corpus walls and infill sit on the unrotated STL's
    vertices, so they carry no placement here.

    The fixture STL is shared with the unit tests and the reachability matrix,
    so it is never edited: the rotated copy is written under
    ``output/placed/``. Translation is not reproduced, because the slicer
    centres the part on the bed as OrcaSlicer's arrange does; the corpus's
    2 mm Y offset is the P1S ``extruder_offset``, applied by the exporter.
    Binary STL only.
    """
    placement = model_entry.get("orca_placement")
    if not placement:
        return stl_path
    deg = float(placement.get("rotate_z_deg", 0.0))
    if deg == 0.0:
        return stl_path
    import struct

    data = stl_path.read_bytes()
    if data[:5] == b"solid" and b"facet" in data[:512]:
        raise SystemExit(f"{model_id}: orca_placement needs a binary STL: {stl_path}")
    count = struct.unpack("<I", data[80:84])[0]
    facets = [struct.unpack("<12f", data[84 + i * 50 : 84 + i * 50 + 48]) for i in range(count)]
    xs = [f[3 + 3 * k] for f in facets for k in range(3)]
    ys = [f[4 + 3 * k] for f in facets for k in range(3)]
    cx, cy = (min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    out = bytearray(data[:84])
    for i, f in enumerate(facets):
        v = list(f)
        for k in range(4):
            # k == 0 is the facet normal: rotate it about the origin.
            ox, oy = (0.0, 0.0) if k == 0 else (cx, cy)
            x, y = v[3 * k] - ox, v[3 * k + 1] - oy
            v[3 * k] = ox + c * x - s * y
            v[3 * k + 1] = oy + s * x + c * y
        out += struct.pack("<12f", *v) + data[84 + i * 50 + 48 : 84 + i * 50 + 50]
    placed_dir = OUTPUT_DIR / "placed"
    placed_dir.mkdir(parents=True, exist_ok=True)
    placed = placed_dir / f"{model_id}_rotz{deg:+.6f}.stl"
    placed.write_bytes(bytes(out))
    return placed


def flatten_like_orca_bundle(
    profile_path: pathlib.Path,
    role: Optional[str] = None,
    config_id: Optional[str] = None,
    bundle_preset_names: Optional[Dict[str, Any]] = None,
) -> pathlib.Path:
    """Collapse a profile's ``inherits`` chain into one file, the way the oracle's
    presets were built, and return the flattened file to slice with.

    Every corpus oracle was sliced from a *user* preset inside an
    ``.orca_printer`` bundle (``build_orca_bundle.py``). Those presets are the
    chain already collapsed key by key, raw string values and all -- for the
    Ender 3 S1 ``P4`` process the bundle preset and the collapsed fixture chain
    differ in zero keys. Loading one is not the same as loading the chain.

    The difference is ``PrintConfigDef::handle_legacy`` (PrintConfig.cpp:7286):
    seven speed/distance keys given as a percentage are *erased* on load, "to
    avoid parsing error". In a chain the erased child key leaves the parent's
    value standing (``config = *default_config; config.apply(config_src)`` in
    ``PresetBundle::load_vendor_configs_from_json``). In a flat user preset
    there is no parent, so the key falls back to the option default. ``P4``
    carries three of them -- ``initial_layer_speed = "35%"``,
    ``support_interface_speed = "100%"``, ``support_object_xy_distance =
    "60%"`` -- and its oracle footer records the defaults, 30 / 80 / 0.35,
    where slicing the chain gave the parents' 15 and friends.

    So the harness reproduces the experiment the oracle ran: flatten, then
    slice. ``pipeline::load_profile_chain`` keeps the vendor-loader semantics,
    which are right for a chain; this is a fixture question, not an engine one.

    Bundling also *renames* the preset: ``build_orca_bundle.py`` writes its own
    ``name`` (and, for a process, its own ``compatible_printers``) into every
    preset it packs, so the oracle footers record the bundle's names --
    ``printer_settings_id = QUO-115 P1S 0.4 nozzle``, not the fixture JSON's
    ``Bambu Lab P1S 0.4 nozzle``. The same machine fixture is packed under three
    different names (QUO-115 / QUO-145 / QUO-149 bundles), so the name is a
    property of the *config*, not of the file: it comes from the manifest's
    ``bundle_preset_names`` block, which was read back out of the ground-truth
    footers. Stamping it here is what makes ``print_settings_id`` /
    ``printer_settings_id`` / ``print_compatible_printers`` agree with the
    oracle; nothing in the engine reads these keys, they only round-trip through
    the footer. See ``tools/footer_parity_classes.json``.
    """
    def resolve(path: pathlib.Path) -> Dict[str, Any]:
        with open(path, encoding="utf-8") as fh:
            data = json.load(fh)
        merged: Dict[str, Any] = {}
        parent = data.get("inherits")
        if parent:
            merged.update(resolve(path.parent / f"{parent}.json"))
        merged.update(data)
        return merged

    stamp: Dict[str, Any] = {}
    if bundle_preset_names and role in ("process", "machine"):
        name = bundle_preset_names.get(role)
        if name:
            stamp["name"] = name
        if role == "process":
            compatible = bundle_preset_names.get("compatible_printers")
            if compatible:
                stamp["compatible_printers"] = compatible
                # The bundle drops the condition when it pins the list, so the
                # pinned list is the only thing the footer can echo.
                stamp["compatible_printers_condition"] = None

    with open(profile_path, encoding="utf-8") as fh:
        if not json.load(fh).get("inherits") and not stamp:
            return profile_path
    flat = resolve(profile_path)
    flat.pop("inherits", None)
    for key, value in stamp.items():
        if value is None:
            flat.pop(key, None)
        else:
            flat[key] = value
    # One fixture file is bundled under several names, so the flattened copy is
    # keyed by the config it was flattened for.
    out_dir = OUTPUT_DIR / "flattened" / (config_id or "shared") / profile_path.parent.name
    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / profile_path.name
    with open(out, "w", encoding="utf-8") as fh:
        json.dump(flat, fh, indent=2)
    return out


def run_compare_slicer(
    manifest: Dict[str, Any],
    slicer_binary: str,
    strict: bool = False,
) -> int:
    """Compare Rust slicer output against Orca oracle baselines.

    When ``strict`` is true, missing STL models or profile JSONs are treated
    as fatal errors instead of per-case SKIPs. This guards against the silent-
    coverage-gap failure mode where the manifest drifts from the fixtures tree
    and every case is skipped — see QUO-185.
    """
    tolerance_policy = manifest["tolerance_policy"]
    cases = manifest["cases"]
    models = {m["id"]: m for m in manifest.get("models", [])}
    configs = {c["id"]: c for c in manifest.get("configs", [])}
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    results: List[Dict[str, Any]] = []
    pass_count = 0
    fail_count = 0
    skip_count = 0
    fatal_errors: List[str] = []

    print(f"Comparing Rust slicer against Orca oracle ({len(cases)} cases)...\n")

    for case in cases:
        case_id = case["id"]
        model_id = case.get("model", "")
        config_id = case.get("config", "")
        baseline_path = resolve_path(case["baseline"])

        if not baseline_path.exists():
            print(f"  SKIP {case_id}: no baseline (run 'extract' first)")
            skip_count += 1
            continue

        model_entry = models.get(model_id)
        config_entry = configs.get(config_id)

        if not model_entry:
            msg = f"{case_id}: model '{model_id}' not found in manifest"
            print(f"  {'FAIL' if strict else 'SKIP'} {msg}")
            if strict:
                fatal_errors.append(msg)
            else:
                skip_count += 1
            continue

        profiles = config_entry.get("profiles") if config_entry else None
        if not profiles:
            msg = f"{case_id}: config '{config_id}' has no profiles defined"
            print(f"  {'FAIL' if strict else 'SKIP'} {msg}")
            if strict:
                fatal_errors.append(msg)
            else:
                skip_count += 1
            continue

        # The names the oracle's bundle gave these presets; without them the
        # footer's three *_settings_id keys carry the fixture JSON's vendor
        # names instead. Absence is loud in strict mode so a new config cannot
        # quietly reintroduce the mismatch.
        preset_names = config_entry.get("bundle_preset_names")
        if not preset_names:
            msg = f"{case_id}: config '{config_id}' has no bundle_preset_names"
            if strict:
                print(f"  FAIL {msg}")
                fatal_errors.append(msg)
                continue
            print(f"  WARN {msg}")

        stl_path = resolve_path(model_entry["path"])
        if not stl_path.exists():
            msg = f"{case_id}: STL not found: {stl_path}"
            print(f"  {'FAIL' if strict else 'SKIP'} {msg}")
            if strict:
                fatal_errors.append(msg)
            else:
                skip_count += 1
            continue

        process_path = resolve_path(profiles["process"])
        machine_path = resolve_path(profiles["machine"])
        filament_path = resolve_path(profiles["filament"])

        missing_profile = None
        for label, path in [("process", process_path), ("machine", machine_path), ("filament", filament_path)]:
            if not path.exists():
                missing_profile = (label, path)
                break

        if missing_profile is not None:
            label, path = missing_profile
            msg = f"{case_id}: {label} profile not found: {path}"
            print(f"  {'FAIL' if strict else 'SKIP'} {msg}")
            if strict:
                fatal_errors.append(msg)
            else:
                skip_count += 1
        else:
            with open(baseline_path, encoding="utf-8") as f:
                baseline = json.load(f)

            # [QUO-188] Tell the slicer to persist its gcode to a
            # per-case temp path so the Tier 2 walkers below can
            # read it. Without this, the slicer ran entirely
            # in-memory and the compare-slicer flow had no way to
            # inspect path length / feed rate / move stats.
            our_gcode_path = OUTPUT_DIR / f"our-gcode-{case_id}.gcode"
            OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

            slicer_output = run_rust_slicer(
                slicer_binary,
                place_model_like_orca(model_id, model_entry, stl_path),
                flatten_like_orca_bundle(process_path, "process", config_id, preset_names),
                flatten_like_orca_bundle(machine_path, "machine", config_id, preset_names),
                flatten_like_orca_bundle(filament_path, "filament", config_id, preset_names),
                output_path=our_gcode_path,
                project_overrides=case.get("project_overrides"),
            )
            if not slicer_output.get("success"):
                err = slicer_output.get("error", "(no error field)")
                print(f"  FAIL {case_id}: slicer error: {err.splitlines()[0][:160]}")
                results.append(
                    {
                        "case_id": case_id,
                        "passed": False,
                        "sliced": False,
                        "error": err,
                        "fields": {},
                    }
                )
                fail_count += 1
                continue

            case_passed = True
            case_results: Dict[str, Any] = {
                "case_id": case_id,
                "sliced": True,
                "warnings": slicer_output.get("warnings", []),
                "fields": {},
            }

            # Filament mm comparison
            oracle_fil_mm = baseline.get("filament_used_mm")
            actual_fil_mm = slicer_output.get("filament_used_mm")
            if oracle_fil_mm is not None and actual_fil_mm is not None:
                passed, delta = check_tolerance(
                    "filament_used_mm", oracle_fil_mm, actual_fil_mm, tolerance_policy
                )
                case_results["fields"]["filament_used_mm"] = {
                    "oracle": oracle_fil_mm,
                    "actual": actual_fil_mm,
                    "delta_pct": delta * 100,
                    "passed": passed,
                }
                if not passed:
                    case_passed = False

            # Layer count comparison
            oracle_layers = baseline.get("layer_count")
            actual_layers = slicer_output.get("layer_count")
            if oracle_layers is not None and actual_layers is not None:
                passed, delta = check_tolerance(
                    "layer_count", oracle_layers, actual_layers, tolerance_policy
                )
                case_results["fields"]["layer_count"] = {
                    "oracle": oracle_layers,
                    "actual": actual_layers,
                    "delta": abs(oracle_layers - actual_layers),
                    "passed": passed,
                }
                if not passed:
                    case_passed = False

            # Print time, like with like. A BBL oracle prints `; model printing
            # time` (total minus the prepare stage), which the baseline records
            # as `time_source: model_time` and our `print_time_seconds` is. A
            # non-BBL oracle (the Creality `*-P4` cases) prints only the
            # whole-file `; estimated printing time (normal mode)`, recorded as
            # `time_source: total_time`, which includes the start G-code's
            # warm-up; it is compared against our `total_time_seconds`.
            oracle_time = baseline.get("print_time_seconds")
            time_basis = "total" if baseline.get("time_source") == "total_time" else "model"
            actual_time = slicer_output.get(
                "total_time_seconds" if time_basis == "total" else "print_time_seconds"
            )
            if oracle_time is not None and actual_time is not None:
                passed, delta = check_tolerance(
                    "print_time_seconds", oracle_time, actual_time, tolerance_policy
                )
                case_results["fields"]["print_time_seconds"] = {
                    "oracle": oracle_time,
                    "actual": actual_time,
                    "basis": time_basis,
                    "delta_pct": delta * 100,
                    "passed": passed,
                }
                if not passed:
                    case_passed = False

            # Filament grams and cm3 - derived from mm, but the oracle prints
            # them independently to 2 decimals so they are worth checking.
            for field in ("filament_used_g", "filament_used_cm3"):
                oracle_v = baseline.get(field)
                actual_v = slicer_output.get(field)
                if oracle_v is None or actual_v is None:
                    continue
                passed, delta = check_tolerance(
                    field, oracle_v, actual_v, tolerance_policy
                )
                case_results["fields"][field] = {
                    "oracle": oracle_v,
                    "actual": actual_v,
                    "delta_pct": delta * 100,
                    "passed": passed,
                }

            # Bounding box, measured off the oracle gcode's own extrusion
            # extents (Orca does not print the model bbox in the header).
            bbox = slicer_output.get("bounding_box") or {}
            case_results["fields"]["bounding_box"] = {
                "actual": [bbox.get("x"), bbox.get("y"), bbox.get("z")],
            }

            # [QUO-188] Tier 2 diagnostic metrics. Best-effort: a
            # read failure on either gcode (missing file, decode
            # error) logs a warning and leaves the Tier 2 cells
            # empty in the markdown — it doesn't fail the case or
            # the run. These metrics are informational; the
            # authoritative pass/fail gate is still filament + layer
            # count above.
            orca_gcode_path = resolve_path(case["orca_gcode"])
            try:
                orca_text = orca_gcode_path.read_text(encoding="utf-8", errors="replace")
                our_text = our_gcode_path.read_text(encoding="utf-8", errors="replace")
                case_results["fields"]["tier2"] = compute_tier2_deltas(orca_text, our_text)
            except OSError as err:
                print(f"    (tier2) skipped for {case_id}: {err}")

            case_results["passed"] = case_passed
            results.append(case_results)

            if case_passed:
                pass_count += 1
            else:
                fail_count += 1

            status = "PASS" if case_passed else "FAIL"
            fil_f = case_results["fields"].get("filament_used_mm", {})
            fil_delta = fil_f.get("delta_pct", 0)
            layer_f = case_results["fields"].get("layer_count", {})
            layer_delta = layer_f.get("delta", 0)
            time_f = case_results["fields"].get("print_time_seconds", {})
            time_delta = time_f.get("delta_pct", 0)
            print(
                f"  {status} {case_id}: filament={fil_delta:+.1f}%, "
                f"time={time_delta:+.1f}%, layers d={layer_delta}"
            )

    results_path = OUTPUT_DIR / "acceptance-rust.json"
    summary = {
        "backend": "rust",
        "tolerance_policy": tolerance_policy,
        "pass_count": pass_count,
        "fail_count": fail_count,
        "skip_count": skip_count,
        "total": len(cases),
        "results": results,
    }
    with open(results_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
        f.write("\n")

    md_path = OUTPUT_DIR / "acceptance-rust.md"
    write_markdown_report(summary, manifest, md_path)

    print(f"\n{'=' * 60}")
    print(f"Results: {pass_count} passed, {fail_count} failed, {skip_count} skipped")
    print(f"JSON:    {results_path}")
    print(f"Report:  {md_path}")

    if strict and fatal_errors:
        print(
            f"\nERROR (--strict): {len(fatal_errors)} missing-fixture error(s). "
            "The acceptance job cannot produce a real Orca comparison until these "
            "are resolved. See tests/acceptance/README.md (QUO-185)."
        )
        for err in fatal_errors:
            print(f"  - {err}")
        return 1

    if strict and pass_count + fail_count == 0:
        print(
            "\nERROR (--strict): no cases actually executed — every case was skipped "
            "for reasons other than missing profiles (e.g. missing baselines). "
            "Run 'extract' before 'compare-slicer' in CI."
        )
        return 1

    return 0


# ── Markdown report ─────────────────────────────────────────────────


def _fmt_seconds(secs: Optional[float]) -> str:
    if secs is None:
        return "N/A"
    secs = int(secs)
    h, rem = divmod(secs, 3600)
    m, s = divmod(rem, 60)
    if h:
        return f"{h}h {m}m {s}s"
    if m:
        return f"{m}m {s}s"
    return f"{s}s"


def _fmt_delta(delta_pct: Optional[float], tolerance_rel: Optional[float]) -> str:
    if delta_pct is None:
        return "N/A"
    sign = "+" if delta_pct >= 0 else ""
    cell = f"{sign}{delta_pct:.1f}%"
    if tolerance_rel is not None:
        marker = "✅" if abs(delta_pct) <= tolerance_rel * 100 else "❌"
        cell = f"{cell} {marker}"
    return cell


def _build_case_lookup(manifest: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
    models = {m["id"]: m for m in manifest.get("models", [])}
    configs = {c["id"]: c for c in manifest.get("configs", [])}
    lookup: Dict[str, Dict[str, Any]] = {}
    for case in manifest.get("cases", []):
        cid = case["id"]
        m = models.get(case.get("model", ""), {})
        c = configs.get(case.get("config", ""), {})
        lookup[cid] = {
            "model_desc": m.get("description", ""),
            "config_desc": c.get("description", ""),
            "machine": c.get("machine", ""),
        }
    return lookup


def write_markdown_report(
    summary: Dict[str, Any],
    manifest: Dict[str, Any],
    output_path: pathlib.Path,
) -> None:
    backend = summary["backend"]
    tolerance_policy = summary["tolerance_policy"]
    pass_count = summary["pass_count"]
    fail_count = summary["fail_count"]
    skip_count = summary["skip_count"]
    total = summary["total"]
    results = summary["results"]

    time_tol_rel = tolerance_policy.get("print_time_seconds", {}).get("relative")
    fil_tol_rel = tolerance_policy.get("filament_used_mm", {}).get("relative")
    layer_tol_abs = tolerance_policy.get("layer_count", {}).get("absolute")

    tol_desc_parts = []
    if time_tol_rel is not None:
        tol_desc_parts.append(f"Time ±{time_tol_rel * 100:.0f}%")
    if fil_tol_rel is not None:
        tol_desc_parts.append(f"Filament ±{fil_tol_rel * 100:.0f}%")
    if layer_tol_abs is not None:
        tol_desc_parts.append(f"Layers ±{layer_tol_abs}")
    tol_desc = ", ".join(tol_desc_parts) if tol_desc_parts else "see manifest"

    generated_at = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M UTC")
    status_icon = "✅" if fail_count == 0 and skip_count == 0 else ("❌" if fail_count > 0 else "⚠️")

    case_lookup = _build_case_lookup(manifest)

    lines: List[str] = []
    lines.append(f"# Acceptance Test Results — {backend} backend")
    lines.append("")
    lines.append(f"**Generated:** {generated_at}  ")
    lines.append(f"**Backend:** `{backend}`  ")
    lines.append(f"**Tolerance:** {tol_desc}  ")
    lines.append(
        f"**Summary:** {status_icon} {pass_count} passed, {fail_count} failed, "
        f"{skip_count} skipped ({total} total)"
    )
    lines.append("")

    # Table header
    lines.append("| Case | Model | Config / Machine | Oracle Time | Actual Time | Time Δ% | Oracle Fil (mm) | Actual Fil (mm) | Fil Δ% | Layers (Orca→Actual) | Status |")
    lines.append("|------|-------|-----------------|-------------|-------------|---------|-----------------|-----------------|--------|----------------------|--------|")

    for r in results:
        case_id = r["case_id"]
        fields = r.get("fields", {})
        passed = r.get("passed", False)

        info = case_lookup.get(case_id, {})
        model_desc = info.get("model_desc", "")
        config_desc = info.get("config_desc", "")
        machine = info.get("machine", "")
        config_cell = f"{config_desc}<br>*{machine}*" if machine else config_desc

        time_f = fields.get("print_time_seconds", {})
        oracle_time = _fmt_seconds(time_f.get("oracle"))
        actual_time = _fmt_seconds(time_f.get("actual"))
        time_delta = _fmt_delta(time_f.get("delta_pct"), time_tol_rel)

        fil_f = fields.get("filament_used_mm", {})
        oracle_fil = f"{fil_f['oracle']:.1f}" if "oracle" in fil_f else "N/A"
        actual_fil = f"{fil_f['actual']:.1f}" if "actual" in fil_f else "N/A"
        fil_delta = _fmt_delta(fil_f.get("delta_pct"), fil_tol_rel)

        layer_f = fields.get("layer_count", {})
        if "oracle" in layer_f and "actual" in layer_f:
            layer_ok = "✅" if layer_f.get("passed", False) else "❌"
            layers = f"{layer_f['oracle']}→{layer_f['actual']} {layer_ok}"
        else:
            layers = "N/A"

        status = "**PASS** ✅" if passed else "**FAIL** ❌"

        lines.append(
            f"| {case_id} | {model_desc} | {config_cell} | {oracle_time} | {actual_time} "
            f"| {time_delta} | {oracle_fil} | {actual_fil} | {fil_delta} | {layers} | {status} |"
        )

    # [QUO-188] Tier 2 diagnostic sections. Populated only when the
    # compare-slicer flow successfully read both Orca + our gcodes;
    # missing for the compare-estimator flow, which doesn't slice.
    if any("tier2" in r.get("fields", {}) for r in results):
        _append_tier2_sections(lines, results)

    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append(
        f"*Oracle source: {manifest.get('oracle_source', 'OrcaSlicer')}. "
        f"Tolerance policy defined in `tests/acceptance/orca_manifest.json`.*"
    )
    lines.append("")

    output_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


# Bucket-name → column header mapping for Tier 2a / 2b tables. Order
# mirrors the Rust oracles (Walls / Solid / Sparse / Gap); Other /
# Support / Support interface aren't surfaced in the table.
_TIER2_BUCKET_COLUMNS: List[Tuple[str, str]] = [
    ("perimeters", "Walls"),
    ("solid_surface", "Solid"),
    ("sparse_infill", "Sparse"),
    ("gap_infill", "Gap"),
]

# Move-stats metric → column header. Matches the Tier 2c oracle's
# five metrics.
_TIER2C_METRIC_COLUMNS: List[Tuple[str, str]] = [
    ("travel_distance_mm", "Travel mm"),
    ("retract_count", "Retract"),
    ("extruding_move_count", "Extruding"),
    ("travel_move_count", "Travel"),
    ("direction_changes_30deg", "Dir Δ (>30°)"),
]


def _fmt_tier2_delta(delta_pct: Optional[float], tolerance_rel: float) -> str:
    """Render a Tier 2 percent-delta cell. `None` → neutral ``—``
    (no signal to compare, e.g. Gap bucket on a cube). Otherwise
    formats with a tolerance-aware ✅ / ❌ marker."""
    if delta_pct is None:
        return "—"
    if not math.isfinite(delta_pct):
        return "∞"
    marker = "✅" if abs(delta_pct) <= tolerance_rel * 100 else "❌"
    return f"{delta_pct:+.1f}% {marker}"


def _append_tier2_sections(lines: List[str], results: List[Dict[str, Any]]) -> None:
    """Append the three Tier 2 diagnostic tables (per-feature path
    length, per-feature mean feed rate, per-layer move statistics)
    to the markdown report."""
    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("## Tier 2 diagnostic metrics")
    lines.append("")
    lines.append(
        "When the Tier 1 time gate diverges, these metrics localize *why*: "
        "which feature's walk is off, which feature's commanded speed is off, "
        "and how the per-layer move counts compare against Orca's."
    )
    lines.append("")

    # ── Tier 2a — per-feature path length ──────────────────────────
    lines.append("### Tier 2a — Per-feature XY path length (QUO-176)")
    lines.append("")
    lines.append("Target per bucket: ±10% vs Orca. Ours minus Orca, percent.")
    lines.append("")
    header_parts = ["Case"] + [name for _, name in _TIER2_BUCKET_COLUMNS]
    lines.append("| " + " | ".join(header_parts) + " |")
    lines.append("|" + "|".join(["---"] * len(header_parts)) + "|")
    for r in results:
        tier2 = r.get("fields", {}).get("tier2", {})
        path_table = tier2.get("tier2a_path", {})
        row = [r["case_id"]]
        for bucket_key, _ in _TIER2_BUCKET_COLUMNS:
            entry = path_table.get(bucket_key)
            row.append(_fmt_tier2_delta(entry.get("delta_pct") if entry else None, 0.10))
        lines.append("| " + " | ".join(row) + " |")
    lines.append("")

    # ── Tier 2b — per-feature mean feed rate ──────────────────────
    lines.append("### Tier 2b — Per-feature mean feed rate (QUO-177)")
    lines.append("")
    lines.append(
        "Target per bucket: ±5% vs Orca on the arithmetic mean of sticky `F` "
        "over every extruding move. Ours minus Orca, percent."
    )
    lines.append("")
    lines.append("| " + " | ".join(header_parts) + " |")
    lines.append("|" + "|".join(["---"] * len(header_parts)) + "|")
    for r in results:
        tier2 = r.get("fields", {}).get("tier2", {})
        feed_table = tier2.get("tier2b_feedrate", {})
        row = [r["case_id"]]
        for bucket_key, _ in _TIER2_BUCKET_COLUMNS:
            entry = feed_table.get(bucket_key)
            row.append(_fmt_tier2_delta(entry.get("delta_pct") if entry else None, 0.05))
        lines.append("| " + " | ".join(row) + " |")
    lines.append("")

    # ── Tier 2c — per-case move statistics ────────────────────────
    lines.append("### Tier 2c — Per-case move statistics (QUO-178)")
    lines.append("")
    lines.append(
        "Target per metric: ±15% vs Orca. Retract / extruding / travel "
        "counts are dimensionless; direction-change count uses a 30° "
        "corner threshold. Ours minus Orca, percent."
    )
    lines.append("")
    move_header = ["Case"] + [name for _, name in _TIER2C_METRIC_COLUMNS]
    lines.append("| " + " | ".join(move_header) + " |")
    lines.append("|" + "|".join(["---"] * len(move_header)) + "|")
    for r in results:
        tier2 = r.get("fields", {}).get("tier2", {})
        stats_table = tier2.get("tier2c_move_stats", {})
        row = [r["case_id"]]
        for metric_key, _ in _TIER2C_METRIC_COLUMNS:
            entry = stats_table.get(metric_key)
            row.append(_fmt_tier2_delta(entry.get("delta_pct") if entry else None, 0.15))
        lines.append("| " + " | ".join(row) + " |")
    lines.append("")



def run_generate_md(manifest: Dict[str, Any], input_path: pathlib.Path) -> int:
    """Generate a markdown report from an existing JSON results file."""
    if not input_path.exists():
        print(f"ERROR: results file not found: {input_path}")
        return 1

    with open(input_path, encoding="utf-8") as f:
        summary = json.load(f)

    md_path = input_path.with_suffix(".md")
    write_markdown_report(summary, manifest, md_path)
    print(f"Report written to {md_path}")
    return 0


# ── Summary report ───────────────────────────────────────────────────


def print_report(manifest: Dict[str, Any]) -> int:
    """Print summary of extracted baselines."""
    cases = manifest["cases"]
    print(f"Acceptance test matrix: {len(cases)} cases\n")

    for case in cases:
        case_id = case["id"]
        baseline_path = resolve_path(case["baseline"])
        if baseline_path.exists():
            with open(baseline_path, encoding="utf-8") as f:
                bl = json.load(f)
            time_src = bl.get("time_source", "?")
            print(
                f"  {case_id}: time={bl.get('print_time_seconds', 'N/A'):.0f}s "
                f"({time_src}), "
                f"filament={bl.get('filament_used_mm', 'N/A')}mm, "
                f"layers={bl.get('layer_count', 'N/A')}"
            )
        else:
            print(f"  {case_id}: no baseline")

    return 0


# ── CLI ──────────────────────────────────────────────────────────────


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Orca Slicer acceptance test runner (QUO-116)"
    )
    subparsers = parser.add_subparsers(dest="phase", help="Phase to run")

    # Extract
    sub_extract = subparsers.add_parser(
        "extract", help="Extract oracle baselines from Orca gcode"
    )

    # Compare-estimator
    sub_compare = subparsers.add_parser(
        "compare-estimator",
        help="Compare time estimator against Orca oracle",
    )
    sub_compare.add_argument(
        "--estimator",
        required=True,
        help="Path to slic3d-time-estimator binary",
    )
    sub_compare.add_argument(
        "--backend",
        choices=["native", "rust"],
        help="Backend to use (sets SLIC3D_BACKEND env var)",
    )

    # Compare-slicer
    sub_slicer = subparsers.add_parser(
        "compare-slicer",
        help="Compare Rust slicer against Orca oracle (slices STL files via the slic3d CLI)",
    )
    sub_slicer.add_argument(
        "--slicer",
        required=True,
        help="Path to slic3d CLI binary (crates/slic3d)",
    )
    sub_slicer.add_argument(
        "--strict",
        action="store_true",
        help=(
            "Treat missing STLs or profile JSONs as fatal errors instead of "
            "per-case SKIPs. Use in CI to catch silent-coverage regressions "
            "(QUO-185)."
        ),
    )

    # Report
    sub_report = subparsers.add_parser(
        "report", help="Print summary of extracted baselines"
    )

    # Generate-md
    sub_genmd = subparsers.add_parser(
        "generate-md",
        help="Generate a markdown report from an existing JSON results file",
    )
    sub_genmd.add_argument(
        "--input",
        help="Path to JSON results file (default: tests/acceptance/output/acceptance-native.json)",
        default=str(OUTPUT_DIR / "acceptance-native.json"),
    )

    args = parser.parse_args()
    manifest = load_manifest()

    if args.phase == "extract":
        return run_extract(manifest)
    elif args.phase == "compare-estimator":
        return run_compare_estimator(
            manifest, args.estimator, backend=args.backend
        )
    elif args.phase == "compare-slicer":
        return run_compare_slicer(manifest, args.slicer, strict=args.strict)
    elif args.phase == "report":
        return print_report(manifest)
    elif args.phase == "generate-md":
        return run_generate_md(manifest, pathlib.Path(args.input))
    else:
        parser.print_help()
        return 1


if __name__ == "__main__":
    sys.exit(main())
