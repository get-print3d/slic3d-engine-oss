#!/usr/bin/env python3
"""Build .orca_printer bundles for the accuracy validation test matrix.

Creates five .orca_printer bundles:

  QUO-115 (baseline coverage, M1..M5 × P1..P5):
  - MA_P1S_accuracy_test.orca_printer        (P1, P2, P3, P5 configs)
  - MB_Ender3S1_accuracy_test.orca_printer   (P4 config)

  QUO-145 (expanded coverage for under-tested settings, M6..M10):
  - MC_P1S_expanded_coverage.orca_printer    (M6..M10 × P1..P3 on 0.4mm)
  - MD_P1S_0.6_nozzle.orca_printer           (M10_P3 on 0.6mm nozzle)

  QUO-149 (filament-dependent settings on M1):
  - MF_P1S_filament_coverage.orca_printer    (M1 × F1..F6 filament overrides)
    Uses MF (not ME, which QUO-219 already took for the phase-B fixture
    bundle). The QUO-149 ticket originally proposed `ME_*`; renamed to MF
    to avoid collision with `ME_P1S_QUO-219_phase_B_fixtures.orca_printer`.

Each bundle contains the machine, process, and filament presets needed
for that machine's test configs. Import all four into Orca Slicer to
slice with the exact same profiles used for comparison.

Test matrix (QUO-115):
  P1 = MA + 0.20mm layer + 15% infill + 2 walls  (baseline)
  P2 = MA + 0.10mm layer + 15% infill + 2 walls  (layer height only)
  P3 = MA + 0.20mm layer + 50% infill + 2 walls  (infill density only)
  P4 = MB + 0.20mm layer + 15% infill + 2 walls  (machine motion only)
  P5 = MA + supports=auto                         (support generation)

New process overrides (QUO-145) — each P-ID flips exactly one setting
relative to the QUO-115 P1 baseline and is globally unique:
  P6  skirt_loops=3                                (target model: M6)
  P7  brim_type=outer_only, brim_width=8           (M6)
  P8  wall_generator=arachne                       (M7)
  P9  arachne + fuzzy_skin=external                (M7)
  P10 spiral_mode=1                                (M8)
  P11 top/bottom_surface_pattern=concentric        (M9)
  P12 top/bottom_surface_pattern=hilbertcurve      (M9)
  P13 enable_arc_fitting=0                         (M10)
  P14 enable_arc_fitting=1, resolution=0.01        (M10)
  P15 0.6mm nozzle (different machine, MD bundle)  (M10)

Slicing matrix (14 slices) — each new model is paired with MA/P1 as
baseline plus a curated subset of the new overrides:
  M6  × {P1, P6, P7}
  M7  × {P1, P8, P9}
  M8  × {P1, P10}
  M9  × {P1, P11, P12}
  M10 × {P13, P14, P15}
"""

import json
import os
import sys
import zipfile
from datetime import datetime
from typing import Any, Dict


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROFILES_DIR = os.path.join(SCRIPT_DIR, "profiles")
OUTPUT_DIR = SCRIPT_DIR

VERSION = "02.02.00.00"


def load_json(path: str) -> Dict[str, Any]:
    with open(path) as f:
        return json.load(f)


def make_process_variant(
    base: Dict[str, Any],
    name: str,
    overrides: Dict[str, Any],
    compatible_printers: list,
) -> Dict[str, Any]:
    """Create a process profile variant by overriding specific settings."""
    variant = dict(base)
    variant["name"] = name
    variant["from"] = "User"
    variant["instantiation"] = "true"
    variant["version"] = VERSION
    variant["print_settings_id"] = ""
    variant["compatible_printers"] = compatible_printers
    # Remove inherits so OrcaSlicer treats this as a standalone user preset,
    # not a derivative of a system profile that might get skipped on import.
    variant.pop("inherits", None)
    variant.update(overrides)
    return variant


def write_orca_printer_bundle(
    output_path: str,
    bundle_id: str,
    printer_name: str,
    printer_json: Dict[str, Any],
    filament_jsons: list,
    process_jsons: list,
) -> None:
    """Create a .orca_printer ZIP bundle."""
    printer_filename = f"printer/{printer_name}.json"
    filament_filenames = [f"filament/{f['name']}.json" for f in filament_jsons]
    process_filenames = [f"process/{p['name']}.json" for p in process_jsons]

    manifest = {
        "version": VERSION,
        "bundle_id": bundle_id,
        "bundle_type": "printer config bundle",
        "printer_preset_name": printer_name,
        "printer_config": [printer_filename],
        "filament_config": filament_filenames,
        "process_config": process_filenames,
    }

    with zipfile.ZipFile(output_path, "w", zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("bundle_structure.json", json.dumps(manifest, indent=4))
        zf.writestr(printer_filename, json.dumps(printer_json, indent=4))
        for fj, fn in zip(filament_jsons, filament_filenames):
            zf.writestr(fn, json.dumps(fj, indent=4))
        for pj, pn in zip(process_jsons, process_filenames):
            zf.writestr(pn, json.dumps(pj, indent=4))

    print(f"  Created {output_path}")


def resolve_bbl_profiles():
    """Load and prepare BBL P1S profiles."""
    machine_common = load_json(os.path.join(PROFILES_DIR, "machine", "fdm_machine_common.json"))
    machine_bbl_common = load_json(os.path.join(PROFILES_DIR, "machine", "fdm_bbl_3dp_001_common.json"))
    machine_leaf = load_json(os.path.join(PROFILES_DIR, "machine", "Bambu_Lab_P1S_0.4_nozzle.json"))

    # Resolve inheritance: fdm_machine_common -> fdm_bbl_3dp_001_common -> P1S 0.4
    machine: Dict[str, Any] = {}
    machine.update(machine_common)
    machine.update(machine_bbl_common)
    machine.update(machine_leaf)
    machine["version"] = VERSION
    machine["from"] = "User"
    machine["printer_settings_id"] = ""
    machine.pop("inherits", None)

    # Load the process profile chain and build a base with key settings resolved
    process_x1c = load_json(os.path.join(PROFILES_DIR, "process", "0.20mm_Standard_BBL_X1C.json"))
    process_base_020 = load_json(os.path.join(PROFILES_DIR, "process", "fdm_process_single_0.20.json"))
    process_base_common = load_json(os.path.join(PROFILES_DIR, "process", "fdm_process_single_common.json"))
    process_root = load_json(os.path.join(PROFILES_DIR, "process", "fdm_process_common.json"))

    # Resolve inheritance: root -> common -> 0.20 -> x1c
    resolved_process: Dict[str, Any] = {}
    resolved_process.update(process_root)
    resolved_process.update(process_base_common)
    resolved_process.update(process_base_020)
    resolved_process.update(process_x1c)
    resolved_process["version"] = VERSION
    resolved_process["print_settings_id"] = ""

    # Load filament profile chain — "Generic PLA @System" to mirror what Orca
    # actually resolves when the user picks "Generic PLA" from the stock
    # filament dropdown on a BBL printer. QUO-115/QUO-145 ground truth was all
    # sliced with this filament (see `; filament_settings_id = "Generic PLA
    # @System"` in every gcode footer). Keeping the bundled and resolved
    # filament identical to Orca's output eliminates the ~2-4% flow/density
    # drift that QUO-154 was filed to close.
    filament_common = load_json(os.path.join(PROFILES_DIR, "filament", "fdm_filament_common.json"))
    filament_pla = load_json(os.path.join(PROFILES_DIR, "filament", "fdm_filament_pla.json"))
    filament_generic = load_json(os.path.join(PROFILES_DIR, "filament", "Generic_PLA.json"))

    resolved_filament: Dict[str, Any] = {}
    resolved_filament.update(filament_common)
    resolved_filament.update(filament_pla)
    resolved_filament.update(filament_generic)
    resolved_filament["version"] = VERSION
    resolved_filament["from"] = "User"
    resolved_filament.pop("inherits", None)

    return machine, resolved_process, resolved_filament


def resolve_bbl_06_profiles():
    """Load and prepare BBL P1S profiles for the 0.6mm nozzle variant.

    Same physical machine as the 0.4 profile so inheritance and retraction /
    kinematics are shared; only the nozzle leaf JSON differs. Line-width
    adjustments appropriate to a 0.6 nozzle are applied as process-variant
    overrides at bundle build time (see main()).
    """
    machine_common = load_json(os.path.join(PROFILES_DIR, "machine", "fdm_machine_common.json"))
    machine_bbl_common = load_json(os.path.join(PROFILES_DIR, "machine", "fdm_bbl_3dp_001_common.json"))
    machine_leaf = load_json(os.path.join(PROFILES_DIR, "machine", "Bambu_Lab_P1S_0.6_nozzle.json"))

    machine: Dict[str, Any] = {}
    machine.update(machine_common)
    machine.update(machine_bbl_common)
    machine.update(machine_leaf)
    machine["version"] = VERSION
    machine["from"] = "User"
    machine["printer_settings_id"] = ""
    machine.pop("inherits", None)

    # Reuse the 0.20mm process chain; nozzle-specific line widths are passed
    # as variant overrides.
    process_x1c = load_json(os.path.join(PROFILES_DIR, "process", "0.20mm_Standard_BBL_X1C.json"))
    process_base_020 = load_json(os.path.join(PROFILES_DIR, "process", "fdm_process_single_0.20.json"))
    process_base_common = load_json(os.path.join(PROFILES_DIR, "process", "fdm_process_single_common.json"))
    process_root = load_json(os.path.join(PROFILES_DIR, "process", "fdm_process_common.json"))

    resolved_process: Dict[str, Any] = {}
    resolved_process.update(process_root)
    resolved_process.update(process_base_common)
    resolved_process.update(process_base_020)
    resolved_process.update(process_x1c)
    resolved_process["version"] = VERSION
    resolved_process["print_settings_id"] = ""

    # Same Generic PLA chain as the 0.4 nozzle path — filament does not depend
    # on nozzle diameter.
    filament_common = load_json(os.path.join(PROFILES_DIR, "filament", "fdm_filament_common.json"))
    filament_pla = load_json(os.path.join(PROFILES_DIR, "filament", "fdm_filament_pla.json"))
    filament_generic = load_json(os.path.join(PROFILES_DIR, "filament", "Generic_PLA.json"))

    resolved_filament: Dict[str, Any] = {}
    resolved_filament.update(filament_common)
    resolved_filament.update(filament_pla)
    resolved_filament.update(filament_generic)
    resolved_filament["version"] = VERSION
    resolved_filament["from"] = "User"
    resolved_filament.pop("inherits", None)

    return machine, resolved_process, resolved_filament


# Line-width overrides for the 0.6mm nozzle variant. Derived from the values
# Orca ships in its built-in 0.6 nozzle process presets (roughly nozzle_dia
# × 1.05 for walls/infill, × 1.17 for initial layer). Without these the
# process would still use the 0.4-nozzle widths baked into the resolved
# process, yielding ground truth that doesn't reflect a real 0.6 print.
NOZZLE_06_LINE_WIDTHS: Dict[str, Any] = {
    "line_width": "0.62",
    "initial_layer_line_width": "0.7",
    "outer_wall_line_width": "0.62",
    "inner_wall_line_width": "0.65",
    "internal_solid_infill_line_width": "0.62",
    "sparse_infill_line_width": "0.62",
    "top_surface_line_width": "0.62",
    "support_line_width": "0.62",
}


def resolve_creality_profiles():
    """Load and prepare Creality Ender-3 S1 profiles."""
    machine_common = load_json(os.path.join(PROFILES_DIR, "creality_machine", "fdm_machine_common.json"))
    machine_creality = load_json(os.path.join(PROFILES_DIR, "creality_machine", "fdm_creality_common.json"))
    machine_leaf = load_json(os.path.join(PROFILES_DIR, "creality_machine", "Creality_Ender3_S1_0.4_nozzle.json"))

    # Resolve inheritance: fdm_machine_common -> fdm_creality_common -> Ender3 S1 0.4
    machine: Dict[str, Any] = {}
    machine.update(machine_common)
    machine.update(machine_creality)
    machine.update(machine_leaf)
    machine["version"] = VERSION
    machine["from"] = "User"
    machine.pop("inherits", None)

    process_leaf = load_json(os.path.join(PROFILES_DIR, "creality_process", "0.20mm_Standard_Creality_Ender3S1.json"))
    process_common = load_json(os.path.join(PROFILES_DIR, "creality_process", "fdm_process_creality_common.json"))
    process_root = load_json(os.path.join(PROFILES_DIR, "creality_process", "fdm_process_common.json"))

    resolved_process: Dict[str, Any] = {}
    resolved_process.update(process_root)
    resolved_process.update(process_common)
    resolved_process.update(process_leaf)
    resolved_process["version"] = VERSION
    resolved_process["print_settings_id"] = ""

    # Match what Orca actually resolved for M*_P4 ground truth — the gcode
    # footer shows "Generic PLA @System" with density=1.24, flow_ratio=0.98,
    # max_volumetric_speed=12, not the vendor-branded Creality Generic PLA.
    # Use the same Generic PLA leaf as the BBL bundle so the full oracle is
    # filament-aligned across machines.
    filament_generic = load_json(os.path.join(PROFILES_DIR, "creality_filament", "Generic_PLA.json"))
    filament_pla = load_json(os.path.join(PROFILES_DIR, "creality_filament", "fdm_filament_pla.json"))
    filament_common = load_json(os.path.join(PROFILES_DIR, "creality_filament", "fdm_filament_common.json"))

    resolved_filament: Dict[str, Any] = {}
    resolved_filament.update(filament_common)
    resolved_filament.update(filament_pla)
    resolved_filament.update(filament_generic)
    resolved_filament["version"] = VERSION
    resolved_filament["from"] = "User"
    resolved_filament.pop("inherits", None)

    return machine, resolved_process, resolved_filament


# QUO-149 isolated single-variable filament overrides. Each entry flips
# exactly one filament setting against the resolved Generic PLA chain so
# oracle failures point directly at the responsible code path. Mirrors the
# QUO-145 process-override design (one setting per F-ID).
#
# F1..F4 should already be wired in the slicer via QUO-115/QUO-154; F5
# depends on QUO-150 (filament shrinkage) which is currently unimplemented;
# F6 exercises the cooling-curve path that may not be fully wired
# (slow_down_layer_time is wired in gcode.rs but fan_max_speed and
# close_fan_the_first_x_layers are not yet plumbed through the loader).
QUO149_FILAMENT_OVERRIDES = [
    (
        "F1 FlowRatio 0.95 @P1S",
        # 5% linear scale on every E value. Validates the filament_flow_ratio
        # multiplier wired through the line-width pipeline (profile.rs).
        {"filament_flow_ratio": ["0.95"]},
    ),
    (
        "F2 Diameter 2.85 @P1S",
        # 2.85mm stock diameter. Volumetric → linear conversion uses
        # filament_diameter; doubling the cross-sectional area halves the
        # E delta per mm of extrusion.
        {"filament_diameter": ["2.85"]},
    ),
    (
        "F3 MaxVolumetric 5 @P1S",
        # 5 mm³/s cap forces the F-cap to bite on M1's outer walls
        # (default outer-wall flow on a 0.42 × 0.20 bead at 200 mm/s is
        # ~17 mm³/s, well above 5).
        {"filament_max_volumetric_speed": ["5"]},
    ),
    (
        "F4 Retraction 2.0 @P1S",
        # Filament-level override of the machine retraction default (0.8
        # for P1S). Validates the override chain in profile.rs:726.
        {"filament_retraction_length": ["2.0"]},
    ),
    (
        "F5 ShrinkageXY 0.5 @P1S",
        # Post-slice XY scaling. 20mm cube → ~20.1mm coordinates in gcode.
        # IMPORTANT — Orca's filament_shrinkage_compensation_{xy,z} is the
        # MEASURED-vs-DESIGN ratio per the OrcaSlicer wiki: "94% if you
        # measure 94mm instead of 100mm". Slicer pre-scales the part by
        # (100 / value) to compensate. So 100% = no shrinkage = no
        # compensation; 99.5% = part comes out 0.5% smaller than design,
        # slicer pre-scales by 1/0.995 ≈ 1.00503 to compensate. Despite
        # the human-readable preset name "ShrinkageXY 0.5" (= "0.5%
        # shrinkage compensation"), the on-disk value is 99.5. UI-enforced
        # floor of 50% (anything below trips "Value is out of range").
        # See QUO-150 for the slicer-side implementation; expect a
        # bounding-box failure pre-QUO-150.
        {
            "filament_shrinkage_compensation_xy": ["99.5"],
            "filament_shrinkage_compensation_z": ["100"],
        },
    ),
    (
        "F6 ABSCooling @P1S",
        # ABS-like cooling: fan disabled, slow-down threshold raised to 8s,
        # first 3 layers fan-off. Exercises the cooling-curve / per-layer
        # F slowdown + M106 emission path.
        {
            "fan_max_speed": ["0"],
            "slow_down_layer_time": ["8"],
            "close_fan_the_first_x_layers": ["3"],
        },
    ),
]


def make_filament_variant(
    base: Dict[str, Any], name: str, overrides: Dict[str, Any], compatible_printers: list
) -> Dict[str, Any]:
    """Create a filament profile variant by overriding specific settings."""
    variant = dict(base)
    variant["name"] = name
    variant["from"] = "User"
    variant["instantiation"] = "true"
    variant["version"] = VERSION
    variant["filament_settings_id"] = [name]
    variant["compatible_printers"] = compatible_printers
    variant.pop("compatible_printers_condition", None)
    variant.pop("inherits", None)
    variant.update(overrides)
    return variant


def main() -> int:
    print("Building accuracy validation .orca_printer bundles...\n")

    timestamp = datetime.now().strftime("%Y%m%d%H%M%S")

    # ── MA: Bambu Lab P1S bundle (P1, P2, P3, P5) ──
    bbl_machine, bbl_process, bbl_filament = resolve_bbl_profiles()
    # Use unique names to avoid collision with built-in system profiles.
    # OrcaSlicer rejects imports whose names match existing system presets.
    bbl_printer_name = "QUO-115 P1S 0.4 nozzle"
    bbl_machine["name"] = bbl_printer_name
    bbl_compat = [bbl_printer_name]

    p1 = make_process_variant(
        bbl_process,
        "P1 Baseline 0.20mm @BBL P1S",
        {},  # no changes
        bbl_compat,
    )

    p2 = make_process_variant(
        bbl_process,
        "P2 LayerHeight 0.10mm @BBL P1S",
        {
            "layer_height": "0.1",
            "initial_layer_print_height": "0.1",
        },
        bbl_compat,
    )

    p3 = make_process_variant(
        bbl_process,
        "P3 Infill50pct 0.20mm @BBL P1S",
        {
            "sparse_infill_density": "50%",
        },
        bbl_compat,
    )

    p5 = make_process_variant(
        bbl_process,
        "P5 SupportsAuto 0.20mm @BBL P1S",
        {
            "enable_support": "1",
            "support_type": "normal(auto)",
        },
        bbl_compat,
    )

    # QUO-156: M11 External-Bridge plumbing check.
    # P16 is P1 with bridge_flow explicitly set to 1.0 to exercise the
    # flow-multiplier plumbing. NOTE: the default BBL P1S process chain
    # already resolves bridge_flow to 1.0 via fdm_process_single_0.20, so
    # P16 vs P1 will produce identical gcode today. Pick a distinct
    # value here (e.g. "0.85") if you want a measurable P16/P1 delta.
    # (P6..P15 are QUO-145's M6..M10 overrides; see the MC/MD bundles below.)
    p16 = make_process_variant(
        bbl_process,
        "P16 BridgeFlow 1.0 0.20mm @BBL P1S",
        {
            "bridge_flow": "1.0",
        },
        bbl_compat,
    )

    bbl_filament["name"] = "QUO-115 Generic PLA @P1S"
    # Scope to the custom printer so Orca surfaces the bundled filament in the
    # dropdown — without this override, the filament inherits the stock BBL
    # `compatible_printers` list and Orca hides it behind "QUO-115 P1S 0.4
    # nozzle", forcing the user to fall back to stock Generic PLA (which is
    # exactly how the original QUO-115 slicing ended up mismatched from the
    # bundled filament).
    bbl_filament["compatible_printers"] = [bbl_printer_name]
    bbl_filament.pop("compatible_printers_condition", None)

    write_orca_printer_bundle(
        output_path=os.path.join(OUTPUT_DIR, "MA_P1S_accuracy_test.orca_printer"),
        bundle_id=f"offline_{bbl_printer_name}_{timestamp}",
        printer_name=bbl_printer_name,
        printer_json=bbl_machine,
        filament_jsons=[bbl_filament],
        process_jsons=[p1, p2, p3, p5, p16],
    )

    # ── MB: Creality Ender-3 S1 bundle (P4) ──
    cr_machine, cr_process, cr_filament = resolve_creality_profiles()
    cr_printer_name = "QUO-115 Ender3S1 0.4 nozzle"
    cr_machine["name"] = cr_printer_name
    cr_compat = [cr_printer_name]

    p4 = make_process_variant(
        cr_process,
        "P4 Baseline 0.20mm @Creality Ender3S1",
        {},  # no changes — the machine motion profile IS the variable
        cr_compat,
    )

    cr_filament["name"] = "QUO-115 Generic PLA @Ender3S1"
    cr_filament["compatible_printers"] = [cr_printer_name]
    cr_filament.pop("compatible_printers_condition", None)

    write_orca_printer_bundle(
        output_path=os.path.join(OUTPUT_DIR, "MB_Ender3S1_accuracy_test.orca_printer"),
        bundle_id=f"offline_{cr_printer_name}_{timestamp}",
        printer_name=cr_printer_name,
        printer_json=cr_machine,
        filament_jsons=[cr_filament],
        process_jsons=[p4],
    )

    # ── MC: QUO-145 expanded coverage on P1S 0.4 (new P6..P14 overrides) ──
    # Each new process variant below introduces exactly one feature flip
    # relative to the QUO-115 P1 baseline (MA bundle). P-IDs are globally
    # unique so `accuracy_runner.py` CONFIGS can key them by a single string
    # and Orca gcode filenames remain unambiguous under the existing
    # `M{N}_P{X}_<desc>_<filament>_<time>.gcode` glob.
    #
    # Baselines for M6..M10 (no overrides beyond defaults) are sliced against
    # MA bundle's P1 preset — no duplicate "P1" variant is emitted here.
    mc_machine, mc_process, mc_filament = resolve_bbl_profiles()
    mc_printer_name = "QUO-145 P1S 0.4 nozzle"
    mc_machine["name"] = mc_printer_name
    mc_compat = [mc_printer_name]

    mc_variants = [
        # Skirt / brim (targets M6).
        make_process_variant(
            mc_process, "P6 Skirt3 0.20mm @BBL P1S",
            {"skirt_loops": "3"},
            mc_compat,
        ),
        make_process_variant(
            mc_process, "P7 BrimOuter8 0.20mm @BBL P1S",
            {"brim_type": "outer_only", "brim_width": "8"},
            mc_compat,
        ),

        # Wall generator / fuzzy skin (targets M7; classic is the default
        # already covered by MA/P1, so only arachne and arachne+fuzzy are
        # added here).
        make_process_variant(
            mc_process, "P8 Arachne 0.20mm @BBL P1S",
            {"wall_generator": "arachne"},
            mc_compat,
        ),
        make_process_variant(
            mc_process, "P9 ArachneFuzzy 0.20mm @BBL P1S",
            {
                "wall_generator": "arachne",
                "fuzzy_skin": "external",
                "fuzzy_skin_thickness": "0.3",
                "fuzzy_skin_point_distance": "0.8",
            },
            mc_compat,
        ),

        # Spiral / vase mode (targets M8). Setting spiral_mode=1 alone makes
        # Orca pop a dialog on preset selection asking to auto-adjust the
        # prerequisite settings (wall_loops=1, top_shell_layers=0, infill=0,
        # supports off, wrapping/clumping detection off, timelapse traditional).
        # Pre-configure them all here so the preset round-trips cleanly and
        # slicing is reproducible without GUI intervention.
        make_process_variant(
            mc_process, "P10 Spiral 0.20mm @BBL P1S",
            {
                "spiral_mode": "1",
                "wall_loops": "1",
                "top_shell_layers": "0",
                "sparse_infill_density": "0%",
                "enable_support": "0",
                "enable_wrapping_detection": "0",
                "timelapse_type": "0",
            },
            mc_compat,
        ),

        # Top/bottom surface patterns (targets M9; monotonic/monotonicline
        # is the default already covered by MA/P1).
        make_process_variant(
            mc_process, "P11 Concentric 0.20mm @BBL P1S",
            {
                "top_surface_pattern": "concentric",
                "bottom_surface_pattern": "concentric",
            },
            mc_compat,
        ),
        make_process_variant(
            mc_process, "P12 Hilbert 0.20mm @BBL P1S",
            {
                "top_surface_pattern": "hilbertcurve",
                "bottom_surface_pattern": "hilbertcurve",
            },
            mc_compat,
        ),

        # Arc fitting (targets M10). P15 (0.6mm nozzle) lives in MD.
        make_process_variant(
            mc_process, "P13 NoArcs 0.20mm @BBL P1S",
            {"enable_arc_fitting": "0"},
            mc_compat,
        ),
        make_process_variant(
            mc_process, "P14 ArcsTight 0.20mm @BBL P1S",
            {"enable_arc_fitting": "1", "resolution": "0.01"},
            mc_compat,
        ),
    ]

    mc_filament["name"] = "QUO-145 Generic PLA @P1S"
    # Scope compatibility to the custom printer so Orca surfaces the bundled
    # filament in the dropdown. Without this the resolved filament keeps its
    # upstream Bambu X1C/P1S/X1E list, which Orca considers incompatible with
    # the custom-named "QUO-145 P1S 0.4 nozzle" preset and silently hides.
    mc_filament["compatible_printers"] = [mc_printer_name]
    mc_filament.pop("compatible_printers_condition", None)

    write_orca_printer_bundle(
        output_path=os.path.join(OUTPUT_DIR, "MC_P1S_expanded_coverage.orca_printer"),
        bundle_id=f"offline_{mc_printer_name}_{timestamp}",
        printer_name=mc_printer_name,
        printer_json=mc_machine,
        filament_jsons=[mc_filament],
        process_jsons=mc_variants,
    )

    # ── MD: QUO-145 P1S with 0.6mm nozzle (M10_P3 only) ──
    md_machine, md_process, md_filament = resolve_bbl_06_profiles()
    md_printer_name = "QUO-145 P1S 0.6 nozzle"
    md_machine["name"] = md_printer_name
    md_compat = [md_printer_name]

    md_variants = [
        make_process_variant(
            md_process, "P15 Nozzle06 0.20mm @BBL P1S",
            NOZZLE_06_LINE_WIDTHS,
            md_compat,
        ),
    ]

    md_filament["name"] = "QUO-145 Generic PLA @P1S 0.6"
    md_filament["compatible_printers"] = [md_printer_name]
    md_filament.pop("compatible_printers_condition", None)

    write_orca_printer_bundle(
        output_path=os.path.join(OUTPUT_DIR, "MD_P1S_0.6_nozzle.orca_printer"),
        bundle_id=f"offline_{md_printer_name}_{timestamp}",
        printer_name=md_printer_name,
        printer_json=md_machine,
        filament_jsons=[md_filament],
        process_jsons=md_variants,
    )

    # ── MF: QUO-149 filament coverage on P1S 0.4 (M1 × F1..F6) ──
    # Filament-only variants. Same printer + baseline P1 process as the
    # MA bundle; only filament changes per F-ID. Each F-variant flips
    # exactly one filament setting against the resolved Generic PLA chain
    # so oracle failures point directly at the responsible code path.
    #
    # Originally specified as "ME_*" in the QUO-149 ticket; renamed to MF
    # after QUO-219 took ME for the phase-B fixture bundle.
    mf_machine, mf_process, mf_filament_base = resolve_bbl_profiles()
    mf_printer_name = "QUO-149 P1S 0.4 nozzle"
    mf_machine["name"] = mf_printer_name
    mf_compat = [mf_printer_name]

    # Single baseline P1 process — F-variants only modulate the filament,
    # the process stays identical to MA/P1 to keep the comparison clean.
    mf_process_baseline = make_process_variant(
        mf_process,
        "P1 Baseline 0.20mm @BBL P1S",
        {},
        mf_compat,
    )

    mf_filament_variants = [
        make_filament_variant(mf_filament_base, name, overrides, mf_compat)
        for name, overrides in QUO149_FILAMENT_OVERRIDES
    ]

    write_orca_printer_bundle(
        output_path=os.path.join(OUTPUT_DIR, "MF_P1S_filament_coverage.orca_printer"),
        bundle_id=f"offline_{mf_printer_name}_{timestamp}",
        printer_name=mf_printer_name,
        printer_json=mf_machine,
        filament_jsons=mf_filament_variants,
        process_jsons=[mf_process_baseline],
    )

    print("\nDone. Import all five .orca_printer files into OrcaSlicer.")
    print("\nQUO-115 baseline configs:")
    print("  P1 = P1S + 0.20mm + 15% infill              (baseline)")
    print("  P2 = P1S + 0.10mm                           (layer height)")
    print("  P3 = P1S + 50% infill                       (infill density)")
    print("  P4 = Ender-3 S1                             (machine motion)")
    print("  P5 = P1S + supports auto                    (support generation)")
    print("\nQUO-145 new overrides (MC unless noted):")
    print("  P6  skirt_loops=3                           (M6)")
    print("  P7  brim outer_only width=8                 (M6)")
    print("  P8  wall_generator=arachne                  (M7)")
    print("  P9  arachne + fuzzy_skin=external           (M7)")
    print("  P10 spiral_mode=1                           (M8)")
    print("  P11 surface_pattern=concentric              (M9)")
    print("  P12 surface_pattern=hilbertcurve            (M9)")
    print("  P13 enable_arc_fitting=0                    (M10)")
    print("  P14 enable_arc_fitting=1 + resolution=0.01  (M10)")
    print("  P15 0.6mm nozzle (MD bundle)                (M10)")
    print("\nSlicing matrix -- 14 slices:")
    print("  M6  x {P1, P6, P7}")
    print("  M7  x {P1, P8, P9}")
    print("  M8  x {P1, P10}")
    print("  M9  x {P1, P11, P12}")
    print("  M10 x {P13, P14, P15}")
    print("\nQUO-156 M11/M12 overrides (MA bundle):")
    print("  M12 twin pillar cap with 50mm gap           (External-Bridge span scaling)")
    print("  P16 P1 settings + bridge_flow=1.0           (flow-multiplier plumbing)")
    print("  Slicing matrix -- 3 slices:")
    print("    M11 x {P1, P16}")
    print("    M12 x {P1}")
    print("\nQUO-149 filament-coverage overrides (MF bundle):")
    print("  F1 filament_flow_ratio=0.95                 (E-axis linear scale)")
    print("  F2 filament_diameter=2.85                   (volumetric -> linear base)")
    print("  F3 filament_max_volumetric_speed=5          (F-cap on outer walls)")
    print("  F4 filament_retraction_length=2.0           (filament-level override)")
    print("  F5 filament_shrinkage_compensation_xy=99.5%   (= 0.5% shrinkage compensation; Orca measures shrunk-vs-design)")
    print("  F6 ABS-like cooling                         (fan_max_speed=0, slow_down=8s)")
    print("  Slicing matrix -- 6 slices:")
    print("    M1 x {F1, F2, F3, F4, F5, F6}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
