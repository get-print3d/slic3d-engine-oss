#!/usr/bin/env python3
"""Extract the flattened profile JSONs out of the .orca_printer bundles.

The QUO-145 coverage configs (P6..P15) only ship inside
``tests/fixtures/accuracy_validation/M{C,D}_*.orca_printer``; the loose
``profiles/`` tree carries only P1..P5, P16..P21 and F1..F6.  Without these,
15 of the 56 ground-truth G-code files have no manifest case and the accuracy
run silently covers 41/56.

The bundle members are already fully flattened (no ``inherits``), so extracting
them verbatim is lossless.  Output goes to ``tests/acceptance/profiles/``.

Usage:
    python tests/acceptance/extract_bundle_profiles.py
"""

from __future__ import annotations

import json
import pathlib
import zipfile

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
FIXTURES = ROOT / "tests" / "fixtures" / "accuracy_validation"
OUT = HERE / "profiles"

BUNDLES = [
    "MC_P1S_expanded_coverage.orca_printer",
    "MD_P1S_0.6_nozzle.orca_printer",
]

# bundle member name -> output file stem
RENAMES = {
    "QUO-145 P1S 0.4 nozzle": "P1S_0.4_nozzle_QUO145",
    "QUO-145 P1S 0.6 nozzle": "P1S_0.6_nozzle_QUO145",
    "QUO-145 Generic PLA @P1S": "Generic_PLA_QUO145",
    "QUO-145 Generic PLA @P1S 0.6": "Generic_PLA_QUO145_0.6",
}


def stem_for(name: str) -> str:
    if name in RENAMES:
        return RENAMES[name]
    # "P6 Skirt3 0.20mm @BBL P1S" -> "P6_Skirt3_0.20mm"
    head = name.split("@")[0].strip()
    return head.replace(" ", "_")


def main() -> int:
    written = []
    for bundle in BUNDLES:
        path = FIXTURES / bundle
        if not path.exists():
            print(f"missing bundle: {path}")
            return 1
        with zipfile.ZipFile(path) as z:
            for member in z.namelist():
                if "/" not in member or not member.endswith(".json"):
                    continue
                kind = member.split("/", 1)[0]
                if kind not in ("printer", "process", "filament"):
                    continue
                doc = json.loads(z.read(member))
                if doc.get("inherits"):
                    print(f"  WARNING: {member} inherits {doc['inherits']!r}")
                sub = {"printer": "machine"}.get(kind, kind)
                dest = OUT / sub / f"{stem_for(doc['name'])}.json"
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.write_text(json.dumps(doc, indent=2, sort_keys=True) + "\n")
                written.append(dest.relative_to(ROOT).as_posix())
    for w in sorted(written):
        print(f"  wrote {w}")
    print(f"{len(written)} profiles extracted to {OUT.relative_to(ROOT).as_posix()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
