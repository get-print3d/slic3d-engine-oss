#!/usr/bin/env python3
"""Accuracy validation runner for QUO-115.

Compares the slicer's output against Orca Slicer ground truth gcode.

Two-phase comparison:
  1. SLICING: Slice each STL with the slicer, compare gcode metrics
     (filament_used_mm, filament_used_g, layer_count) against Orca.
  2. TIME ESTIMATION: Run time estimator on both Orca and the slicer's gcode,
     compare print_time_seconds.

Usage:
    # Run everything (requires both slic3d and slic3d-time-estimator):
    python accuracy_runner.py --slicer PATH --estimator PATH

    # Time estimation only (just needs estimator + Orca gcode):
    python accuracy_runner.py --estimator PATH --phase estimate

    # Slicing only:
    python accuracy_runner.py --slicer PATH --phase slice
"""

import argparse
import json
import os
import pathlib
import re
import subprocess
import sys
from typing import Any, Dict, List, Optional, Tuple

SCRIPT_DIR = pathlib.Path(__file__).resolve().parent
ORCA_DIR = SCRIPT_DIR / "orca-ground-truth"
STL_DIR = SCRIPT_DIR
PROFILES_DIR = SCRIPT_DIR / "profiles"
OUTPUT_DIR = SCRIPT_DIR / "slicer-output"


# ── Test matrix ──────────────────────────────────────────────────────

MODELS = {
    "M1": "M1_calibration_cube_20mm.stl",
    "M2": "M2_overhang_shelves.stl",
    "M3": "M3_bridge_pillars.stl",
    "M4": "M4_thin_wall_cylinder.stl",
    "M5": "M5_multi_feature_part.stl",
}

# Each profile config: (machine_dir, process_overrides, filament_dir)
# machine_dir and filament_dir are relative to PROFILES_DIR
CONFIGS = {
    "P1": {
        "machine_dir": "machine",
        "filament_dir": "filament",
        "process_base": "process",
        "overrides": {},
        "description": "Baseline 0.20mm",
    },
    "P2": {
        "machine_dir": "machine",
        "filament_dir": "filament",
        "process_base": "process",
        "overrides": {"layer_height": "0.1", "initial_layer_print_height": "0.1"},
        "description": "Layer height 0.10mm",
    },
    "P3": {
        "machine_dir": "machine",
        "filament_dir": "filament",
        "process_base": "process",
        "overrides": {"sparse_infill_density": "50%"},
        "description": "Infill 50%",
    },
    "P4": {
        "machine_dir": "creality_machine",
        "filament_dir": "creality_filament",
        "process_base": "creality_process",
        "overrides": {},
        "description": "Ender-3 S1 machine",
    },
    "P5": {
        "machine_dir": "machine",
        "filament_dir": "filament",
        "process_base": "process",
        "overrides": {"enable_support": "1", "support_type": "normal(auto)"},
        "description": "Supports auto",
    },
    # ── QUO-149 isolated single-variable filament overrides (M1 × F1..F6) ──
    # Same machine + baseline P1 process as P1; only the filament changes.
    # `filament_overrides` is applied on top of the resolved Generic_PLA
    # chain in resolve_profile_for_config(); failures point directly at the
    # responsible code path. See profiles/filament/F{1..6}_*.json and
    # tests/fixtures/accuracy_validation/README.md for per-variant rationale.
    "F1": {
        "machine_dir": "machine",
        "filament_dir": "filament",
        "process_base": "process",
        "overrides": {},
        "filament_overrides": {"filament_flow_ratio": ["0.95"]},
        "description": "F1 filament_flow_ratio=0.95",
    },
    "F2": {
        "machine_dir": "machine",
        "filament_dir": "filament",
        "process_base": "process",
        "overrides": {},
        "filament_overrides": {"filament_diameter": ["2.85"]},
        "description": "F2 filament_diameter=2.85",
    },
    "F3": {
        "machine_dir": "machine",
        "filament_dir": "filament",
        "process_base": "process",
        "overrides": {},
        "filament_overrides": {"filament_max_volumetric_speed": ["5"]},
        "description": "F3 filament_max_volumetric_speed=5",
    },
    "F4": {
        "machine_dir": "machine",
        "filament_dir": "filament",
        "process_base": "process",
        "overrides": {},
        "filament_overrides": {"filament_retraction_length": ["2.0"]},
        "description": "F4 filament_retraction_length=2.0 (overrides machine 0.8)",
    },
    "F5": {
        "machine_dir": "machine",
        "filament_dir": "filament",
        "process_base": "process",
        "overrides": {},
        # Orca's filament_shrinkage_compensation_{xy,z} is the
        # measured-vs-design ratio per the OrcaSlicer wiki: "94% if you
        # measure 94mm instead of 100mm". Slicer pre-scales by
        # (100 / value). 100% = no compensation; 99.5% = compensate for
        # 0.5% shrinkage (scale by 1/0.995 ≈ 1.00503). UI floor 50%.
        # See QUO-149 / QUO-150 for the human-vs-Orca semantic gap.
        "filament_overrides": {
            "filament_shrinkage_compensation_xy": ["99.5"],
            "filament_shrinkage_compensation_z": ["100"],
        },
        "description": "F5 filament_shrinkage_compensation_xy=99.5% (= 0.5% shrinkage compensation, QUO-150)",
    },
    "F6": {
        "machine_dir": "machine",
        "filament_dir": "filament",
        "process_base": "process",
        "overrides": {},
        "filament_overrides": {
            "fan_max_speed": ["0"],
            "slow_down_layer_time": ["8"],
            "close_fan_the_first_x_layers": ["3"],
        },
        "description": "F6 ABS-like cooling (fan_max_speed=0, slow_down=8s)",
    },
}


def case_in_matrix(model_id: str, config_id: str) -> bool:
    """Filter the MODELS × CONFIGS cartesian product to known-valid pairs.

    QUO-149's F-variants only ground-truth M1 (the simplest geometry that
    still exercises filament scaling); skipping the M2..M5 × F1..F6 cells
    here keeps the runner output uncluttered. P-variants stay full-matrix.
    """
    if config_id.startswith("F"):
        return model_id == "M1"
    return True


def find_orca_gcode(model_id: str, config_id: str) -> Optional[pathlib.Path]:
    """Find the Orca ground truth gcode file for a given model+config."""
    pattern = f"{model_id}_{config_id}_*"
    matches = list(ORCA_DIR.glob(pattern))
    if len(matches) == 1:
        return matches[0]
    if len(matches) > 1:
        print(f"  WARNING: multiple matches for {pattern}: {matches}", file=sys.stderr)
        return matches[0]
    return None


def parse_orca_gcode_metadata(gcode_path: pathlib.Path) -> Dict[str, Any]:
    """Extract metadata from Orca gcode header and footer comments."""
    text = gcode_path.read_text(errors="replace")
    metadata: Dict[str, Any] = {}

    # Header: total layer number
    m = re.search(r"; total layer number:\s*(\d+)", text)
    if m:
        metadata["layer_count"] = int(m.group(1))

    # Header: model printing time and total estimated time
    # BBL profiles include both; Creality/generic profiles may omit this line entirely.
    m = re.search(r"; model printing time:\s*(.+?);\s*total estimated time:\s*(.+)", text)
    if m:
        metadata["model_time_str"] = m.group(1).strip()
        metadata["total_time_str"] = m.group(2).strip()
        metadata["model_time_seconds"] = parse_time_string(m.group(1).strip())
        metadata["total_time_seconds"] = parse_time_string(m.group(2).strip())

    # Fallback: parse time from filename (e.g. "M1_P4_calibration_cube_20mm_PLA_23m34s.gcode")
    fname = gcode_path.stem
    m_fname = re.search(r"(\d+h)?(\d+m)(\d+s)?$", fname.replace("_", ""))
    if m_fname and "total_time_seconds" not in metadata:
        metadata["total_time_seconds"] = parse_time_string(fname.split("_PLA_")[-1] if "_PLA_" in fname else "")
        metadata["total_time_str"] = fname.split("_PLA_")[-1] if "_PLA_" in fname else ""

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


def run_time_estimator(
    estimator_binary: str,
    gcode_path: pathlib.Path,
    machine_profile: Optional[pathlib.Path] = None,
    filament_profile: Optional[pathlib.Path] = None,
) -> Optional[Dict[str, Any]]:
    """Run slic3d-time-estimator on a gcode file and return parsed JSON output."""
    cmd = [estimator_binary, "--gcode", str(gcode_path), "--json"]
    if machine_profile:
        cmd.extend(["--machine", str(machine_profile)])
    if filament_profile:
        cmd.extend(["--filament", str(filament_profile)])

    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
        if result.returncode != 0:
            print(f"  ERROR: estimator failed (exit {result.returncode}): {result.stderr[:200]}")
            return None
        return json.loads(result.stdout)
    except (subprocess.TimeoutExpired, json.JSONDecodeError, FileNotFoundError) as e:
        print(f"  ERROR: {e}")
        return None


def run_slicer(
    slicer_binary: str,
    model_path: pathlib.Path,
    machine_profile: pathlib.Path,
    process_profile: pathlib.Path,
    filament_profile: pathlib.Path,
    output_gcode: pathlib.Path,
    result_json: pathlib.Path,
) -> Optional[Dict[str, Any]]:
    """Run slic3d slicer on a model and return parsed JSON result."""
    cmd = [
        slicer_binary,
        "--stl", str(model_path),
        "--machine", str(machine_profile),
        "--process", str(process_profile),
        "--filament", str(filament_profile),
        "--output", str(output_gcode),
        "--json-output", str(result_json),
    ]

    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=300)
        if result.returncode != 0:
            print(f"  ERROR: slicer failed (exit {result.returncode}): {result.stderr[:200]}")
            return None
        if result_json.exists():
            return json.loads(result_json.read_text())
        return None
    except (subprocess.TimeoutExpired, json.JSONDecodeError, FileNotFoundError) as e:
        print(f"  ERROR: {e}")
        return None


def pct_diff(expected: float, actual: float) -> float:
    """Calculate percentage difference."""
    if expected == 0:
        return 0.0 if actual == 0 else float("inf")
    return ((actual - expected) / expected) * 100.0


def format_pct(val: float) -> str:
    """Format percentage with sign."""
    return f"{val:+.1f}%"


def run_estimation_phase(
    estimator_binary: str,
) -> List[Dict[str, Any]]:
    """Phase 1: Run time estimator on Orca gcode files and compare."""
    print("\n" + "=" * 70)
    print("PHASE: TIME ESTIMATION (estimator vs Orca gcode metadata)")
    print("=" * 70)

    results = []
    for model_id in sorted(MODELS.keys()):
        for config_id in sorted(CONFIGS.keys()):
            if not case_in_matrix(model_id, config_id):
                continue
            orca_gcode = find_orca_gcode(model_id, config_id)
            if not orca_gcode:
                print(f"  SKIP {model_id}_{config_id}: no Orca gcode found")
                continue

            orca_meta = parse_orca_gcode_metadata(orca_gcode)

            # Compare against MODEL printing time (excludes startup/warmup),
            # not total estimated time. Startup time varies wildly between
            # machines and is irrelevant for quoting purposes.
            orca_time = orca_meta.get("model_time_seconds")
            time_source = "model"
            if orca_time is None:
                # Fallback for profiles that don't report model time separately
                orca_time = orca_meta.get("total_time_seconds")
                time_source = "total"
            if orca_time is None:
                print(f"  SKIP {model_id}_{config_id}: no time metadata in Orca gcode")
                continue

            # Run our estimator on the Orca gcode
            est_result = run_time_estimator(estimator_binary, orca_gcode)
            if not est_result:
                continue

            est_time = est_result.get("print_time_seconds", 0)
            time_diff = pct_diff(orca_time, est_time)

            row = {
                "model": model_id,
                "config": config_id,
                "time_source": time_source,
                "orca_model_time_s": orca_meta.get("model_time_seconds"),
                "orca_total_time_s": orca_meta.get("total_time_seconds"),
                "orca_time_s": orca_time,
                "est_time_s": round(est_time, 1),
                "time_diff_pct": round(time_diff, 1),
                "orca_filament_mm": orca_meta.get("filament_used_mm"),
                "est_filament_mm": round(est_result.get("filament_used_mm", 0), 2),
                "orca_layers": orca_meta.get("layer_count"),
                "est_layers": est_result.get("layer_count"),
            }

            status = "PASS" if abs(time_diff) <= 10.0 else "FAIL"
            label = f"({time_source} time)"
            print(f"  {model_id}_{config_id}: Orca={orca_time:.0f}s, Est={est_time:.1f}s, "
                  f"diff={format_pct(time_diff)} {label} [{status}]")
            results.append(row)

    return results


def print_summary(results: List[Dict[str, Any]], phase: str) -> None:
    """Print a summary table of results."""
    if not results:
        print(f"\nNo results for {phase}.")
        return

    print(f"\n{'=' * 70}")
    print(f"SUMMARY: {phase}")
    print(f"{'=' * 70}")
    print(f"{'Model':<6} {'Config':<6} {'Orca Time':>10} {'Our Time':>10} {'Diff':>8} {'Status':>8}")
    print("-" * 54)

    pass_count = 0
    fail_count = 0
    total_abs_diff = 0.0

    for r in results:
        diff = r["time_diff_pct"]
        status = "PASS" if abs(diff) <= 10.0 else "FAIL"
        if status == "PASS":
            pass_count += 1
        else:
            fail_count += 1
        total_abs_diff += abs(diff)

        print(f"{r['model']:<6} {r['config']:<6} {r['orca_time_s']:>9.0f}s {r['est_time_s']:>9.1f}s "
              f"{format_pct(diff):>8} {status:>8}")

    avg_diff = total_abs_diff / len(results) if results else 0
    print("-" * 54)
    print(f"Total: {len(results)} tests, {pass_count} passed, {fail_count} failed")
    print(f"Average absolute error: {avg_diff:.1f}%")


def resolve_profile_for_config(config_id: str, profile_type: str) -> pathlib.Path:
    """Build a resolved (flattened) profile JSON for a given config.

    The slic3d CLI takes single profile files, not inheritance chains.
    This merges the full chain into one file.
    """
    import build_orca_bundle  # co-located script that resolves chains

    resolved_dir = OUTPUT_DIR / "resolved_profiles"
    resolved_dir.mkdir(parents=True, exist_ok=True)

    config = CONFIGS[config_id]

    if profile_type == "machine":
        if config["machine_dir"] == "machine":
            _, proc, _ = build_orca_bundle.resolve_bbl_profiles()
            machine_common = build_orca_bundle.load_json(
                str(PROFILES_DIR / config["machine_dir"] / "fdm_machine_common.json"))
            machine_mid = build_orca_bundle.load_json(
                str(PROFILES_DIR / config["machine_dir"] / "fdm_bbl_3dp_001_common.json"))
            machine_leaf = build_orca_bundle.load_json(
                str(PROFILES_DIR / config["machine_dir"] / "Bambu_Lab_P1S_0.4_nozzle.json"))
            resolved = {}
            resolved.update(machine_common)
            resolved.update(machine_mid)
            resolved.update(machine_leaf)
        else:
            machine_common = build_orca_bundle.load_json(
                str(PROFILES_DIR / config["machine_dir"] / "fdm_machine_common.json"))
            machine_mid = build_orca_bundle.load_json(
                str(PROFILES_DIR / config["machine_dir"] / "fdm_creality_common.json"))
            machine_leaf = build_orca_bundle.load_json(
                str(PROFILES_DIR / config["machine_dir"] / "Creality_Ender3_S1_0.4_nozzle.json"))
            resolved = {}
            resolved.update(machine_common)
            resolved.update(machine_mid)
            resolved.update(machine_leaf)
    elif profile_type == "filament":
        # QUO-154: both BBL and Creality configs resolve to Orca's "Generic PLA
        # @System" preset — that's what every QUO-115/QUO-145 ground-truth gcode
        # footer reports (density=1.24, flow_ratio=0.98, max_volumetric_speed=12).
        # We used to resolve different vendor-specific filaments here, which
        # silently introduced a 2-4% flow/density drift between the slicer and
        # Orca. Both bundles now share the Generic_PLA leaf.
        filament_common = build_orca_bundle.load_json(
            str(PROFILES_DIR / config["filament_dir"] / "fdm_filament_common.json"))
        filament_pla = build_orca_bundle.load_json(
            str(PROFILES_DIR / config["filament_dir"] / "fdm_filament_pla.json"))
        filament_leaf = build_orca_bundle.load_json(
            str(PROFILES_DIR / config["filament_dir"] / "Generic_PLA.json"))
        resolved = {}
        resolved.update(filament_common)
        resolved.update(filament_pla)
        resolved.update(filament_leaf)
        # QUO-149: F-variants apply isolated single-setting filament
        # overrides on top of the resolved Generic PLA chain. Stays a
        # no-op for P1..P5 (no filament_overrides key).
        resolved.update(config.get("filament_overrides", {}))
    elif profile_type == "process":
        if config["process_base"] == "process":
            root = build_orca_bundle.load_json(str(PROFILES_DIR / "process/fdm_process_common.json"))
            common = build_orca_bundle.load_json(str(PROFILES_DIR / "process/fdm_process_single_common.json"))
            base020 = build_orca_bundle.load_json(str(PROFILES_DIR / "process/fdm_process_single_0.20.json"))
            leaf = build_orca_bundle.load_json(str(PROFILES_DIR / "process/0.20mm_Standard_BBL_X1C.json"))
            resolved = {}
            resolved.update(root)
            resolved.update(common)
            resolved.update(base020)
            resolved.update(leaf)
        else:
            root = build_orca_bundle.load_json(str(PROFILES_DIR / "creality_process/fdm_process_common.json"))
            common = build_orca_bundle.load_json(
                str(PROFILES_DIR / "creality_process/fdm_process_creality_common.json"))
            leaf = build_orca_bundle.load_json(
                str(PROFILES_DIR / "creality_process/0.20mm_Standard_Creality_Ender3S1.json"))
            resolved = {}
            resolved.update(root)
            resolved.update(common)
            resolved.update(leaf)
        # Apply config-specific overrides
        resolved.update(config["overrides"])
    else:
        raise ValueError(f"Unknown profile type: {profile_type}")

    out_path = resolved_dir / f"{config_id}_{profile_type}.json"
    out_path.write_text(json.dumps(resolved, indent=2))
    return out_path


def run_slicing_phase(slicer_binary: str) -> List[Dict[str, Any]]:
    """Phase 2: Slice STLs with the slicer, compare gcode metrics against Orca."""
    print("\n" + "=" * 70)
    print("PHASE: SLICING (slicer vs Orca gcode metrics)")
    print("=" * 70)

    results = []
    for model_id in sorted(MODELS.keys()):
        stl_path = STL_DIR / MODELS[model_id]
        if not stl_path.exists():
            print(f"  SKIP {model_id}: STL not found at {stl_path}")
            continue

        for config_id in sorted(CONFIGS.keys()):
            if not case_in_matrix(model_id, config_id):
                continue
            orca_gcode = find_orca_gcode(model_id, config_id)
            if not orca_gcode:
                print(f"  SKIP {model_id}_{config_id}: no Orca gcode found")
                continue

            orca_meta = parse_orca_gcode_metadata(orca_gcode)

            # Resolve profiles
            machine_prof = resolve_profile_for_config(config_id, "machine")
            process_prof = resolve_profile_for_config(config_id, "process")
            filament_prof = resolve_profile_for_config(config_id, "filament")

            # Run slicer
            case_dir = OUTPUT_DIR / f"{model_id}_{config_id}"
            case_dir.mkdir(parents=True, exist_ok=True)
            output_gcode = case_dir / "generated.gcode"
            result_json = case_dir / "result.json"

            slicer_result = run_slicer(
                slicer_binary, stl_path,
                machine_prof, process_prof, filament_prof,
                output_gcode, result_json,
            )
            if not slicer_result:
                print(f"  ERROR {model_id}_{config_id}: slicer failed")
                continue

            # Compare metrics
            our_filament_mm = slicer_result.get("filament_used_mm", 0)
            our_filament_g = slicer_result.get("filament_used_g", 0)
            our_layers = slicer_result.get("layer_count", 0)
            our_time = slicer_result.get("print_time_seconds", 0)

            orca_filament_mm = orca_meta.get("filament_used_mm", 0)
            orca_filament_g = orca_meta.get("filament_used_g", 0)
            orca_layers = orca_meta.get("layer_count", 0)

            filament_mm_diff = pct_diff(orca_filament_mm, our_filament_mm) if orca_filament_mm else None
            filament_g_diff = pct_diff(orca_filament_g, our_filament_g) if orca_filament_g else None
            layer_diff = our_layers - orca_layers if orca_layers else None

            row = {
                "phase": "slice",
                "model": model_id,
                "config": config_id,
                "orca_filament_mm": orca_filament_mm,
                "our_filament_mm": round(our_filament_mm, 2),
                "filament_mm_diff_pct": round(filament_mm_diff, 1) if filament_mm_diff is not None else None,
                "orca_filament_g": orca_filament_g,
                "our_filament_g": round(our_filament_g, 2),
                "filament_g_diff_pct": round(filament_g_diff, 1) if filament_g_diff is not None else None,
                "orca_layers": orca_layers,
                "our_layers": our_layers,
                "layer_diff": layer_diff,
                "our_time_s": round(our_time, 1),
            }

            # Pass/fail: layers must match exactly, filament within 5%
            layer_ok = layer_diff == 0 if layer_diff is not None else True
            filament_ok = abs(filament_mm_diff) <= 5.0 if filament_mm_diff is not None else True
            status = "PASS" if (layer_ok and filament_ok) else "FAIL"

            parts = []
            if filament_mm_diff is not None:
                parts.append(f"filament={format_pct(filament_mm_diff)}")
            if layer_diff is not None:
                parts.append(f"layers={'OK' if layer_diff == 0 else layer_diff:+d}")
            detail = ", ".join(parts)
            print(f"  {model_id}_{config_id}: {detail} [{status}]")
            results.append(row)

    return results


def print_slicing_summary(results: List[Dict[str, Any]]) -> None:
    """Print summary for slicing phase."""
    if not results:
        print("\nNo slicing results.")
        return

    print(f"\n{'=' * 70}")
    print("SUMMARY: Slicing Comparison")
    print(f"{'=' * 70}")
    print(f"{'Model':<6} {'Config':<6} {'Orca fil mm':>12} {'Our fil mm':>11} {'Diff':>8} {'Layers':>8} {'Status':>8}")
    print("-" * 66)

    pass_count = 0
    fail_count = 0

    for r in results:
        fdiff = r.get("filament_mm_diff_pct")
        ldiff = r.get("layer_diff")
        layer_ok = ldiff == 0 if ldiff is not None else True
        filament_ok = abs(fdiff) <= 5.0 if fdiff is not None else True
        status = "PASS" if (layer_ok and filament_ok) else "FAIL"
        if status == "PASS":
            pass_count += 1
        else:
            fail_count += 1

        fdiff_str = format_pct(fdiff) if fdiff is not None else "N/A"
        ldiff_str = "OK" if ldiff == 0 else f"{ldiff:+d}" if ldiff is not None else "N/A"

        print(f"{r['model']:<6} {r['config']:<6} {r.get('orca_filament_mm', 0):>11.1f} "
              f"{r.get('our_filament_mm', 0):>11.1f} {fdiff_str:>8} {ldiff_str:>8} {status:>8}")

    print("-" * 66)
    print(f"Total: {len(results)} tests, {pass_count} passed, {fail_count} failed")


def main() -> int:
    parser = argparse.ArgumentParser(description="QUO-115 Accuracy Validation Runner")
    parser.add_argument("--slicer", help="Path to slic3d slicer binary")
    parser.add_argument("--estimator", help="Path to slic3d-time-estimator binary")
    parser.add_argument("--phase", choices=["estimate", "slice", "all"], default="all",
                        help="Which phase to run (default: all)")
    args = parser.parse_args()

    if args.phase in ("estimate", "all") and not args.estimator:
        print("ERROR: --estimator required for estimation phase")
        return 1

    if args.phase in ("slice", "all") and not args.slicer:
        print("ERROR: --slicer required for slicing phase")
        return 1

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    all_results = []
    failures = 0

    if args.phase in ("estimate", "all"):
        est_results = run_estimation_phase(args.estimator)
        all_results.extend(est_results)
        print_summary(est_results, "Time Estimation")
        failures += sum(1 for r in est_results if abs(r.get("time_diff_pct", 0)) > 10.0)

    if args.phase in ("slice", "all"):
        slice_results = run_slicing_phase(args.slicer)
        all_results.extend(slice_results)
        print_slicing_summary(slice_results)
        for r in slice_results:
            ldiff = r.get("layer_diff")
            fdiff = r.get("filament_mm_diff_pct")
            if (ldiff is not None and ldiff != 0) or (fdiff is not None and abs(fdiff) > 5.0):
                failures += 1

    # Write results to JSON
    report_path = SCRIPT_DIR / "accuracy_report.json"
    report = {
        "test_count": len(all_results),
        "results": all_results,
    }
    report_path.write_text(json.dumps(report, indent=2))
    print(f"\nFull report written to: {report_path}")

    return 1 if failures > 0 else 0


if __name__ == "__main__":
    raise SystemExit(main())
