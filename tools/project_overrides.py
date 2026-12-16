#!/usr/bin/env python3
"""Keep each corpus case's project settings in the manifest, read from its oracle.

    python tools/project_overrides.py            # report what the manifest would get
    python tools/project_overrides.py --write    # (re)write the per-case blocks
    python tools/project_overrides.py --check    # gate: manifest == oracle footers

Some of the config a G-code was sliced with lives in neither the printer, the
process nor the filament preset: it is *project* state, saved in the 3MF and
applied last (`out.apply(this->project_config)` in
`PresetBundle::full_fff_config`, PresetBundle.cpp:2859). The corpus was sliced
by hand in the GUI, so that state is whatever the project held: the plate type
chosen in the plate dropdown, where the wipe tower was dragged, the colour of
the filament slot, the AMS layout, the flush volumes. A harness that slices
only the three presets runs a different experiment.

The oracle footer records every one of those values, so they are copied from
it, per case, into `"project_overrides"` in `tests/acceptance/orca_manifest.json`,
and the runner passes each as `--set key=value`. The copy is checked, not
trusted: `--check` fails when a manifest block no longer equals its footer.

Keys, and the ones deliberately left out:

* Upstream's own list of project options, `s_project_options`
  (PresetBundle.cpp:37-51, unchanged in 2.3.2): `flush_volumes_vector`,
  `flush_volumes_matrix`, `filament_colour`, `filament_colour_type`,
  `filament_multi_colour`, `wipe_tower_x`, `wipe_tower_y`,
  `wipe_tower_rotation_angle`, `curr_bed_type`, `flush_multiplier`,
  `nozzle_volume_type`, `filament_map_mode`, `filament_map`.
  - `curr_bed_type` selects which `*_plate_temp` the start G-code heats the bed
    to (`bed_temperature_initial_layer_single`), so it moves the G-code body.
  - `wipe_tower_x`, `wipe_tower_y` are per-plate vectors. The footer writes
    each twice (GCode.cpp:5150-5152): the current plate's value with three
    decimals, then the full serialization; the last line is the one read.
* `extruder_ams_count`: the GUI's AMS layout, stored per printer in the app
  config rather than the project (PresetBundle.cpp:1887-1889), but just as
  absent from the three presets.
* NOT `extruder_colour`: `append_full_config` writes the *filament* colour
  under that key (GCode.cpp:5153-5154), so the project's extruder colour is not
  in the footer at all. Copying the line would put `filament_colour`'s value
  into another option; the footer text matches once the exporter reproduces
  the substitution.
* NOT `filament_ids`: it is not project state but derived from the filament
  presets (`filament_ids.emplace_back(preset->filament_id)`, PresetBundle.cpp;
  OrcaSlicer.cpp:3066-3070), which the pipeline does.
"""

from __future__ import annotations

import argparse
import collections
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MANIFEST = os.path.join(ROOT, "tests", "acceptance", "orca_manifest.json")

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from footer_parity import read_config_block  # noqa: E402

# `s_project_options` (PresetBundle.cpp:37-51), in upstream's order.
S_PROJECT_OPTIONS = [
    "flush_volumes_vector",
    "flush_volumes_matrix",
    "filament_colour",
    "filament_colour_type",
    "filament_multi_colour",
    "wipe_tower_x",
    "wipe_tower_y",
    "wipe_tower_rotation_angle",
    "curr_bed_type",
    "flush_multiplier",
    "nozzle_volume_type",
    "filament_map_mode",
    "filament_map",
]
PROJECT_KEYS = S_PROJECT_OPTIONS + ["extruder_ams_count"]


def overrides_from_footer(path):
    block = read_config_block(path)
    out = collections.OrderedDict()
    for key in PROJECT_KEYS:
        if key not in block:
            raise SystemExit("%s: the footer has no %s" % (path, key))
        # A key written twice keeps the full serialization, the last line.
        out[key] = block[key].split(" || ")[-1]
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--write", action="store_true")
    g.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    with open(MANIFEST, encoding="utf-8") as fh:
        manifest = json.load(fh, object_pairs_hook=collections.OrderedDict)

    stale = []
    for case in manifest["cases"]:
        want = overrides_from_footer(os.path.join(ROOT, case["orca_gcode"]))
        have = case.get("project_overrides")
        if have != want:
            stale.append(case["id"])
        if args.write:
            case["project_overrides"] = want
        elif not args.check:
            print(case["id"], json.dumps(want))

    if args.write:
        with open(MANIFEST, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(manifest, fh, indent=2)
            fh.write("\n")
        print("wrote project_overrides for %d cases (%d changed)" % (len(manifest["cases"]), len(stale)))
    elif args.check:
        if stale:
            print("FAIL: project_overrides differ from the oracle footer for: %s" % ", ".join(stale))
            return 1
        print("OK: project_overrides match the oracle footers (%d cases)." % len(manifest["cases"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
