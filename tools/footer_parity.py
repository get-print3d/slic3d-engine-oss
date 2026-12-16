#!/usr/bin/env python3
"""Compare the `; key = value` config block of our G-code against the oracle's.

    python tools/footer_parity.py                 # report, from tests/acceptance/output
    python tools/footer_parity.py --case M1-P1    # one case, every differing key
    python tools/footer_parity.py --check         # gate: fail on an unclassified difference
    python tools/footer_parity.py --output DIR    # read our-gcode-*.gcode from DIR

Both OrcaSlicer and this port write the full resolved config between
`; CONFIG_BLOCK_START` and `; CONFIG_BLOCK_END` (upstream `append_full_config`).
Comparing the two blocks, case by case, is the cheapest end-to-end check that
the configuration the slicer *ran with* is the one the oracle ran with: a
profile-resolution bug, a missing inheritance step or a project setting the
harness does not supply shows up here before it shows up as a geometry or time
difference.

Every difference is reported per key, aggregated over the cases:

* `missing`  the oracle has the key, our block does not;
* `extra`    our block has the key, the oracle's does not;
* `value`    both have it and the text differs.

`tools/footer_parity_classes.json` classifies known differences. An entry is
`{"key": ..., "kind": "missing|extra|value|any", "class": ..., "why": ...}`,
optionally narrowed with `"cases": [...]`. `--check` exits non-zero when a
difference is not covered by a class, and also when a class no longer matches
anything (a fixed difference should lose its entry, so the list stays honest).

`--check` additionally validates each case's manifest `plate_index` against its
ground-truth footer: the footer's first `wipe_tower_x` / `wipe_tower_y` line is
`get_at(plate_index)`, so the recorded index has to select the scalar the oracle
printed out of the serialized vector on the second line. That field is the only
surviving record of which plate the corpus was captured on, and it is derived
from the very values it has to reproduce, so it is checked, not trusted.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from collections import defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MANIFEST = os.path.join(ROOT, "tests", "acceptance", "orca_manifest.json")
DEFAULT_OUTPUT = os.path.join(ROOT, "tests", "acceptance", "output")
CLASSES = os.path.join(ROOT, "tools", "footer_parity_classes.json")


def read_config_block(path):
    """`{key: value}` from the `; key = value` lines of the config block.

    A key written more than once keeps every value, joined by ` || ` in file
    order: upstream writes `wipe_tower_x` / `wipe_tower_y` twice, once as the
    current plate's value with three decimals and once serialized in full.
    """
    out = {}
    inside = False
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            s = line.rstrip("\r\n")
            if s.startswith("; CONFIG_BLOCK_START"):
                inside = True
                continue
            if s.startswith("; CONFIG_BLOCK_END"):
                break
            if not inside or not s.startswith("; "):
                continue
            body = s[2:]
            eq = body.find(" = ")
            if eq < 0:
                # `; key =` with an empty value.
                if body.endswith(" ="):
                    _put(out, body[:-2], "")
                continue
            _put(out, body[:eq], body[eq + 3:])
    return out


def _put(out, key, value):
    out[key] = value if key not in out else out[key] + " || " + value


def diff_case(ours, oracle):
    diffs = []
    for k in sorted(set(ours) | set(oracle)):
        if k not in ours:
            diffs.append((k, "missing", oracle[k], None))
        elif k not in oracle:
            diffs.append((k, "extra", None, ours[k]))
        elif ours[k] != oracle[k]:
            diffs.append((k, "value", oracle[k], ours[k]))
    return diffs


def load_classes(path):
    if not os.path.exists(path):
        return []
    with open(path, encoding="utf-8") as fh:
        return json.load(fh)["classes"]


def check_plate_index(case, oracle):
    """Does `case["plate_index"]` select the scalar the oracle's footer printed?

    Returns a list of complaints, empty when the index is consistent (or when
    the case records none / the footer carries only one line for the key).
    """
    if "plate_index" not in case:
        return ["%s: no plate_index recorded" % case["id"]]
    idx = case["plate_index"]
    out = []
    for key in ("wipe_tower_x", "wipe_tower_y"):
        raw = oracle.get(key)
        if raw is None or " || " not in raw:
            continue
        scalar_text, vector_text = raw.split(" || ", 1)
        try:
            scalar = float(scalar_text)
            vector = [float(v) for v in vector_text.split(",")]
        except ValueError:
            continue
        if idx >= len(vector):
            out.append("%s: plate_index %d is past %s's %d values"
                       % (case["id"], idx, key, len(vector)))
        # The scalar is printed with three decimals, the vector raw.
        elif abs(vector[idx] - scalar) >= 5e-4:
            out.append("%s: plate_index %d gives %s = %g, oracle printed %g"
                       % (case["id"], idx, key, vector[idx], scalar))
    return out


def classify(classes, case_id, key, kind):
    for i, c in enumerate(classes):
        if c["key"] != key:
            continue
        if c.get("kind", "any") not in ("any", kind):
            continue
        if "cases" in c and case_id not in c["cases"]:
            continue
        return i
    return None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--output", default=DEFAULT_OUTPUT, help="directory holding our-gcode-<case>.gcode")
    ap.add_argument("--case", help="print every difference of one case")
    ap.add_argument("--check", action="store_true", help="fail on unclassified or stale classes")
    ap.add_argument("--classes", default=CLASSES)
    ap.add_argument("--json", metavar="PATH", help="dump the per-key aggregate")
    args = ap.parse_args(argv)

    with open(MANIFEST, encoding="utf-8") as fh:
        manifest = json.load(fh)
    classes = load_classes(args.classes)
    used = set()

    agg = defaultdict(lambda: {"cases": [], "samples": []})
    unclassified = []
    plate_complaints = []
    compared = 0
    for case in manifest["cases"]:
        cid = case["id"]
        if args.case and cid != args.case:
            continue
        ours_path = os.path.join(args.output, "our-gcode-%s.gcode" % cid)
        if not os.path.exists(ours_path):
            print("SKIP %s: %s not found" % (cid, ours_path))
            continue
        oracle = read_config_block(os.path.join(ROOT, case["orca_gcode"]))
        ours = read_config_block(ours_path)
        if not oracle or not ours:
            print("SKIP %s: empty config block (oracle %d keys, ours %d)" % (cid, len(oracle), len(ours)))
            continue
        compared += 1
        plate_complaints.extend(check_plate_index(case, oracle))
        for key, kind, ov, uv in diff_case(ours, oracle):
            if args.case:
                print("%-7s %-45s oracle=%r ours=%r" % (kind, key, (ov or "")[:80], (uv or "")[:80]))
            ci = classify(classes, cid, key, kind)
            a = agg[(key, kind)]
            a["cases"].append(cid)
            if len(a["samples"]) < 2:
                a["samples"].append((cid, ov, uv))
            if ci is None:
                unclassified.append((cid, key, kind))
            else:
                used.add(ci)

    if not args.case:
        by_class = defaultdict(list)
        for (key, kind), a in sorted(agg.items()):
            ci = classify(classes, a["cases"][0], key, kind)
            label = classes[ci]["class"] if ci is not None else "UNCLASSIFIED"
            by_class[label].append((key, kind, a))
        print("compared %d cases, %d distinct (key, kind) differences\n" % (compared, len(agg)))
        for label in sorted(by_class, key=lambda l: (l != "UNCLASSIFIED", l)):
            rows = by_class[label]
            print("== %s (%d)" % (label, len(rows)))
            for key, kind, a in rows:
                cid, ov, uv = a["samples"][0]
                print("  %-7s %-42s %2d cases  e.g. %s oracle=%r ours=%r"
                      % (kind, key, len(a["cases"]), cid, (ov or "")[:50], (uv or "")[:50]))
            print()

    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump({"%s|%s" % k: v for k, v in agg.items()}, fh, indent=1)

    if args.check:
        stale = [c for i, c in enumerate(classes) if i not in used]
        bad = False
        if unclassified:
            bad = True
            keys = sorted({(k, kind) for _, k, kind in unclassified})
            print("FAIL: %d unclassified difference(s) over %d key(s):" % (len(unclassified), len(keys)))
            for k, kind in keys:
                print("    %-7s %s" % (kind, k))
        if stale and not args.case:
            bad = True
            print("FAIL: %d class(es) match nothing any more; delete them:" % len(stale))
            for c in stale:
                print("    %s %s (%s)" % (c.get("kind", "any"), c["key"], c["class"]))
        if plate_complaints:
            bad = True
            print("FAIL: %d manifest plate_index(es) disagree with the ground truth:"
                  % len(plate_complaints))
            for line in plate_complaints:
                print("    %s" % line)
        if bad:
            return 1
        print("OK: every footer difference is classified.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
