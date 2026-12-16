#!/usr/bin/env python3
"""Regenerate OrcaSlicer ground truth from the command line.

    python tools/orca_oracle.py --out case.gcode \\
        --machine tests/fixtures/accuracy_validation/profiles/machine/Bambu_Lab_P1S_0.4_nozzle.json \\
        --process tests/fixtures/accuracy_validation/profiles/process/0.20mm_Standard_BBL_X1C.json \\
        --filament tests/fixtures/accuracy_validation/profiles/filament/Generic_PLA.json \\
        tests/fixtures/accuracy_validation/M1_calibration_cube_20mm.stl

    # two cubes on two filaments, prime tower on
    python tools/orca_oracle.py --out mm.gcode --machine ... --process ... \\
        --filament a.json --filament b.json --filament-ids 1,2 \\
        --set process:enable_prime_tower=1 cube.stl cube.stl

The 56-case corpus under ``tests/fixtures/accuracy_validation/orca-ground-truth``
was captured from the OrcaSlicer 2.3.2 GUI and covers single-extruder prints
only. This wraps the installed OrcaSlicer's headless CLI so ground truth for
anything else (multi-material, the wipe tower, ...) can be produced on demand.

What it does
------------
1. Flattens each profile's ``inherits`` chain (sibling ``<parent>.json`` files,
   parent first, child overriding -- the same resolution the reachability
   runner and ``pipeline::load_profile_chain`` use). Profiles that are already
   flat (``.orca_printer`` bundle presets) pass through unchanged.
2. Applies ``--set role:key=value`` overlays. A value containing ``;`` becomes a
   JSON list (``--set filament:nozzle_temperature=220;220``); a value that
   parses as JSON is used as such, with numbers and bools stringified the way
   preset files store them (``--set process:enable_prime_tower=1`` writes
   ``"1"``; a bare JSON ``1`` is rejected by the CLI's loader).
3. Applies the three fix-ups the CLI needs to run headless at all (see below).
4. Runs ``orca-slicer.exe --slice 0 --outputdir <tmp> --load-settings
   "machine;process" --load-filaments "f1;f2" [--load-filament-ids ids]
   model...`` and copies ``plate_1.gcode`` to ``--out``.

The CLI fix-ups, and why (OrcaSlicer 2.3.2, ``src/OrcaSlicer.cpp``)
------------------------------------------------------------------
* ``from`` is forced to ``"User"``: ``load_config_file`` rejects anything but
  ``system`` / ``User`` / ``user``, and ``system`` makes the CLI look the preset
  up under ``resources/profiles/BBL/*_full``, which the Windows install lacks.
* The process's ``compatible_printers`` gains ``""`` (and the machine's name).
  A ``User`` machine without ``inherits`` has an empty "system name", and the
  compatibility check (``OrcaSlicer.cpp`` "process not compatible with
  printer") compares ``compatible_printers`` against exactly that.
* ``extruder_variant_list`` is cut to its first variant. The BBL machine
  profiles list ``"Direct Drive Standard,Direct Drive High Flow"``, which makes
  ``support_different_extruders`` true, and
  ``update_values_to_printer_extruders_for_multiple_filaments`` then indexes
  per-variant filament keys a user/fixture filament preset does not carry: the
  process dies with 0xC0000005 (exit -1073741819). That was the first probe's
  crash. The GUI uses variant 0 (``Standard``) for these profiles anyway, so
  every per-variant array still resolves to the same index.

``curr_bed_type`` is a project setting the GUI remembers per plate; the corpus
was captured on ``High Temp Plate``. Pass ``--set process:curr_bed_type="High
Temp Plate"`` (the default here) to match it; it only moves ``M140``/``M190``.

Trust
-----
Verified 2026-09-16 against the corpus: re-slicing M1-P1 with the installed
2.3.2 build reproduces every G/M motion line of
``M1_P1_calibration_cube_20mm_PLA_15m26s.gcode`` and the header totals
(1221.05 mm, 3.64 g, 15m26s, 100 layers), from the *fixture* profiles, once the
filament start/end G-code is set to what the corpus's CONFIG_BLOCK recorded
(the truth used OrcaSlicer's bundled ``Generic PLA @System``; the fixture copy's
start G-code adds one ``M106 P3 S255``). Remaining differences are only in the
``; CONFIG_BLOCK`` echo and the model label id. Re-run that check
(``--verify-corpus``) after upgrading OrcaSlicer before trusting new output.
"""

from __future__ import annotations

import argparse
import difflib
import glob
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
FIXTURES = os.path.join(REPO, "tests", "fixtures", "accuracy_validation")
PROFILES = os.path.join(FIXTURES, "profiles")
DEFAULT_ORCA = r"C:\Program Files\OrcaSlicer\orca-slicer.exe"


def flatten_profile(path, seen=None):
    """Resolve ``inherits`` through sibling files, parent first."""
    seen = seen if seen is not None else []
    real = os.path.realpath(path)
    if real in seen:
        return {}
    seen.append(real)
    with open(path, encoding="utf-8") as fh:
        cfg = json.load(fh)
    out = {}
    parent = cfg.get("inherits")
    if parent:
        parent_path = os.path.join(os.path.dirname(path), parent + ".json")
        if not os.path.exists(parent_path):
            raise SystemExit("orca_oracle: %s inherits missing %s" % (path, parent_path))
        out.update(flatten_profile(parent_path, seen))
    for k, v in cfg.items():
        if k == "inherits":
            continue
        out[k] = v
    return out


def parse_value(raw):
    """OrcaSlicer's JSON presets store every value as a string (or a list of
    strings); `load_from_json` rejects a bare JSON number or bool with "invalid
    json type". So numbers, bools and list elements are stringified."""
    def as_preset(v):
        if isinstance(v, list):
            return [as_preset(x) for x in v]
        if isinstance(v, bool):
            return "1" if v else "0"
        if isinstance(v, (int, float)):
            return str(v)
        return v
    try:
        return as_preset(json.loads(raw))
    except ValueError:
        pass
    if ";" in raw:
        return raw.split(";")
    return raw


def apply_overlays(cfgs, sets):
    for s in sets:
        m = re.match(r"^(machine|process|filament(?:\d+)?):([A-Za-z0-9_]+)=(.*)$", s)
        if not m:
            raise SystemExit("orca_oracle: bad --set %r (want role:key=value)" % s)
        role, key, raw = m.groups()
        value = parse_value(raw)
        if role == "filament":
            targets = cfgs["filament"]
        elif role.startswith("filament"):
            targets = [cfgs["filament"][int(role[len("filament"):]) - 1]]
        else:
            targets = [cfgs[role]]
        for t in targets:
            t[key] = value


def cli_fixups(cfgs):
    machine = cfgs["machine"]
    for c in [machine, cfgs["process"], *cfgs["filament"]]:
        c["from"] = "User"
        c.pop("inherits", None)
    for f in cfgs["filament"]:
        f.setdefault("filament_is_support", ["0"])
    evl = machine.get("extruder_variant_list")
    if isinstance(evl, list) and evl:
        machine["extruder_variant_list"] = [str(evl[0]).split(",")[0]]
    cp = list(cfgs["process"].get("compatible_printers") or [])
    for name in ("", machine.get("name", "")):
        if name not in cp:
            cp.append(name)
    cfgs["process"]["compatible_printers"] = cp


def run_orca(orca, models, cfgs, filament_ids, workdir, timeout):
    os.makedirs(workdir, exist_ok=True)
    paths = {}
    for role in ("machine", "process"):
        p = os.path.join(workdir, role + ".json")
        with open(p, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(cfgs[role], fh, indent=1)
        paths[role] = p
    fpaths = []
    for i, f in enumerate(cfgs["filament"]):
        p = os.path.join(workdir, "filament%d.json" % (i + 1))
        with open(p, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(f, fh, indent=1)
        fpaths.append(p)
    outdir = os.path.join(workdir, "out")
    shutil.rmtree(outdir, ignore_errors=True)
    os.makedirs(outdir)
    cmd = [orca, "--debug", "3", "--slice", "0", "--outputdir", outdir,
           "--load-settings", paths["machine"] + ";" + paths["process"],
           "--load-filaments", ";".join(fpaths)]
    if filament_ids:
        cmd += ["--load-filament-ids", filament_ids]
    cmd += [os.path.abspath(m) for m in models]
    r = subprocess.run(cmd, capture_output=True, text=True, errors="replace", timeout=timeout)
    log = os.path.join(workdir, "orca.log")
    with open(log, "w", encoding="utf-8") as fh:
        fh.write(r.stdout + r.stderr)
    gcodes = sorted(glob.glob(os.path.join(outdir, "plate_*.gcode")))
    if r.returncode != 0 or not gcodes:
        tail = "\n".join((r.stdout + r.stderr).splitlines()[-15:])
        raise SystemExit("orca_oracle: OrcaSlicer exited %d, no G-code (log: %s)\n%s"
                         % (r.returncode, log, tail))
    return gcodes[0]


def motion_lines(path):
    with open(path, encoding="utf-8", errors="replace") as fh:
        return [ln.rstrip("\r\n") for ln in fh if ln[:1] in ("G", "M", "T")]


def verify_corpus(orca, timeout):
    """Re-slice M1-P1 and compare against the checked-in ground truth."""
    gt = glob.glob(os.path.join(FIXTURES, "orca-ground-truth", "M1_P1_*.gcode"))[0]
    cfgs = {
        "machine": flatten_profile(os.path.join(PROFILES, "machine", "Bambu_Lab_P1S_0.4_nozzle.json")),
        "process": flatten_profile(os.path.join(PROFILES, "process", "0.20mm_Standard_BBL_X1C.json")),
        "filament": [flatten_profile(os.path.join(PROFILES, "filament", "Generic_PLA.json"))],
    }
    # The corpus's CONFIG_BLOCK records the start/end G-code of OrcaSlicer's
    # bundled "Generic PLA @System", not the fixture copy (whose start G-code
    # adds an `M106 P3 S255` above 45 C bed). Match what the truth recorded.
    apply_overlays(cfgs, ['process:curr_bed_type="High Temp Plate"'])
    for f in cfgs["filament"]:
        f["filament_start_gcode"] = ["; Filament gcode\n"]
        f["filament_end_gcode"] = ["; filament end gcode\n"]
    cli_fixups(cfgs)
    work = tempfile.mkdtemp(prefix="orca_oracle_")
    out = run_orca(orca, [os.path.join(FIXTURES, "M1_calibration_cube_20mm.stl")], cfgs, None, work, timeout)
    a, b = motion_lines(gt), motion_lines(out)
    with open(out, encoding="utf-8", errors="replace") as fh:
        gen = next((ln.strip() for ln in fh if ln.startswith("; generated by")), "?")
    diffs = sum(1 for d in difflib.ndiff(a, b) if d[:1] in "+-")
    print("orca_oracle: %s" % gen)
    print("orca_oracle: M1-P1 motion lines: truth %d, oracle %d, differing %d" % (len(a), len(b), diffs))
    print("orca_oracle: work dir %s" % work)
    return 0 if diffs == 0 else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("models", nargs="*", help="STL/3MF inputs, in object order")
    ap.add_argument("--machine")
    ap.add_argument("--process")
    ap.add_argument("--filament", action="append", default=[], help="repeat once per filament, in order")
    ap.add_argument("--filament-ids", help="per-model 1-based filament index, e.g. 1,2")
    ap.add_argument("--set", action="append", default=[], metavar="ROLE:KEY=VALUE",
                    help="role is machine, process, filament (all) or filamentN")
    ap.add_argument("--out", help="where to write the G-code")
    ap.add_argument("--workdir", help="keep flattened profiles + log here (default: temp)")
    ap.add_argument("--orca", default=os.environ.get("ORCA_SLICER", DEFAULT_ORCA))
    ap.add_argument("--timeout", type=int, default=900)
    ap.add_argument("--verify-corpus", action="store_true",
                    help="re-slice M1-P1 and compare with the corpus ground truth")
    args = ap.parse_args(argv)

    if not os.path.exists(args.orca):
        raise SystemExit("orca_oracle: OrcaSlicer not found at %s (set --orca or ORCA_SLICER)" % args.orca)
    if args.verify_corpus:
        return verify_corpus(args.orca, args.timeout)
    if not (args.models and args.machine and args.process and args.filament and args.out):
        ap.error("models, --machine, --process, --filament and --out are required")

    cfgs = {
        "machine": flatten_profile(args.machine),
        "process": flatten_profile(args.process),
        "filament": [flatten_profile(f) for f in args.filament],
    }
    sets = list(args.set)
    if "curr_bed_type" not in " ".join(sets):
        sets.insert(0, 'process:curr_bed_type="High Temp Plate"')
    apply_overlays(cfgs, sets)
    cli_fixups(cfgs)
    work = args.workdir or tempfile.mkdtemp(prefix="orca_oracle_")
    gcode = run_orca(args.orca, args.models, cfgs, args.filament_ids, work, args.timeout)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    shutil.copyfile(gcode, args.out)
    print("orca_oracle: wrote %s (profiles + log in %s)" % (args.out, work))
    return 0


if __name__ == "__main__":
    sys.exit(main())
