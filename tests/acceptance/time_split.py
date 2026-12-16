#!/usr/bin/env python3
"""Split the print-time gap into estimator error and exporter error.

    python tests/acceptance/time_split.py                 # run the instrument, render
    python tests/acceptance/time_split.py --ts ts.txt     # render a saved run

Two columns per case, both in percent:

* ``est``  our ``GCodeProcessor`` on OrcaSlicer's *own* G-code against the time
  OrcaSlicer printed in that file. Pure estimator error: the G-code is theirs.
* ``exp``  our reported time (``acceptance-rust.json``) against our processor on
  OrcaSlicer's G-code. Pure exporter error: the instrument is the same on both
  sides, so its bias cancels.

``ours vs Orca`` = (1 + est) * (1 + exp) - 1, up to rounding.

BBL files are compared on model time (``; model printing time``, total minus
the prepare stage), which is what the pipeline reports. The non-BBL ``*-P4``
files print only a whole-file time (``; estimated printing time (normal
mode)``), so ``est`` uses our whole-file time there; ``exp`` compares like with
like on the basis the harness used (``basis`` in the JSON: model time for
BBL, whole-file time for the ``*-P4`` cases).

The instrument is ``gcode::gcode_processor::tests::oracle_time_split``
(ignored by default); it configures the processor exactly as ``pipeline.rs``.
"""
import argparse
import json
import pathlib
import statistics
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]


def run_instrument() -> str:
    cmd = ["cargo", "test", "--release", "-p", "slic3r-core", "--lib", "oracle_time_split",
           "--", "--ignored", "--nocapture"]
    out = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    lines = [l for l in out.stdout.splitlines() if l.startswith("TS ")]
    if not lines:
        sys.exit("instrument produced no TS lines:\n" + out.stderr[-2000:])
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ts", help="saved TS output instead of running the instrument")
    ap.add_argument("--json", default=str(ROOT / "tests/acceptance/output/acceptance-rust.json"))
    args = ap.parse_args()
    text = pathlib.Path(args.ts).read_text() if args.ts else run_instrument()
    ours = {}
    if pathlib.Path(args.json).exists():
        for r in json.load(open(args.json))["results"]:
            f = r.get("fields", {}).get("print_time_seconds")
            if r.get("sliced") and f:
                ours[r["case_id"]] = (f["actual"], f.get("basis", "model"))
    rows = []
    for line in text.splitlines():
        _, cid, bbl, hm, ht, total, prepare = line.split()
        bbl, hm, ht, total, prepare = int(bbl), float(hm), float(ht), float(total), float(prepare)
        model = total - prepare
        est = 100 * (model - hm) / hm if bbl and hm > 0 else 100 * (total - ht) / ht
        exp = None
        if cid in ours:
            actual, basis = ours[cid]
            mine = total if basis == "total" else model
            exp = 100 * (actual - mine) / mine
        rows.append((cid, bbl, est, exp))
    print(f"{'case':<9} {'kind':<5} {'est %':>8} {'exp %':>8}")
    for cid, bbl, est, exp in rows:
        e = f"{exp:+8.3f}" if exp is not None else f"{'-':>8}"
        print(f"{cid:<9} {'BBL' if bbl else 'P4':<5} {est:+8.3f} {e}")
    for kind, want in (("BBL", 1), ("P4", 0)):
        es = [r[2] for r in rows if r[1] == want]
        xs = [r[3] for r in rows if r[1] == want and r[3] is not None]
        if es:
            msg = f"{kind} ({len(es)}): est median {statistics.median(es):+.3f}% [{min(es):+.2f} .. {max(es):+.2f}]"
            if xs:
                msg += (f"; exp median {statistics.median(xs):+.3f}% [{min(xs):+.2f} .. {max(xs):+.2f}],"
                        f" within 1%: {sum(1 for x in xs if abs(x) <= 1)}/{len(xs)}")
            print(msg)
    return 0


if __name__ == "__main__":
    sys.exit(main())
