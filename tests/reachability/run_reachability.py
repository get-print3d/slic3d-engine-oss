"""Does each ported feature actually run when a profile turns it on?

    python tests/reachability/run_reachability.py            # the CI gate
    python tests/reachability/run_reachability.py --verbose  # + every measurement
    python tests/reachability/run_reachability.py --only spiral_vase,brim
    python tests/reachability/run_reachability.py --write-expected

=============================================================================
WHY THIS EXISTS
=============================================================================

Five subsystems in this port have been finished, unit-tested, marked done and
then found -- waves later, by accident -- never to have run on a real slice:

  * both support generators, while the pipeline step that calls them was a stub
    that only cleared the layers;
  * `CoolingBuffer` and `SpiralVase`, ported but never added to the export
    filter chain, which also left the pressure equalizer they feed inert;
  * twelve scarf-seam options, parsed and validated with no consumer at all;
  * `FillAdaptive` and `Lightning`, tested against hand-built inputs the caller
    never builds;
  * pressure advance, emitted only from a branch `_do_export` makes
    structurally unreachable on a single-extruder print.

Every one of them compiled, and every one of them had green tests. A unit test
cannot catch this, because a unit test calls the thing directly -- it is the
one caller that is guaranteed to exist. `tools/option_audit.py` catches the
narrowest shape of it, an option whose name no source file mentions, and it
reported all of the options above as *consumed*.

This harness asks the question from the other end. For each feature it slices a
real model through the real `slic3d` CLI twice: once with a profile that turns
the feature on, once with the same profile with the feature off. Then it looks
for a **signature** in the emitted G-code -- something the feature leaves
behind and nothing else does.

=============================================================================
WHAT A SIGNATURE HAS TO SATISFY
=============================================================================

A signature names one metric from `gcode_metrics.py` and two predicates:

    "signature": {
      "metric": {"name": "role_moves", "role": "Brim"},
      "on":  "> 0",     # must hold on the feature-enabled slice
      "off": "== 0"     # must hold on the control slice
    }

Both are checked on every run, and the `off` half is not a formality: it is
what makes the measurement worth anything. A signature that reads the same with
the feature disabled proves nothing about the feature, and the harness fails
loudly on one (`NOT-FALSIFIABLE`) rather than quietly counting it as a pass.
If you hit that, you have not found the feature's fingerprint yet -- keep
looking rather than weakening the predicate.

Some features have no absolute fingerprint but a solid relative one -- a
pattern change that alters path length, a style selector that dispatches to a
different generator. Those use `ratio` (on / off) instead of `on` / `off`.

=============================================================================
WHAT THE RESULT MEANS
=============================================================================

    PRESENT           the `on` predicate held: the feature left its mark.
    MISSING           it did not. Either the feature does not run, or the
                      profile does not enable it, or the model does not
                      exercise it -- in that order of likelihood, and the
                      matrix entry's `model_note` says why the model is a fair
                      test.
    NOT-FALSIFIABLE   the `off` predicate did not hold. A harness defect, not
                      an engine finding: the signature does not distinguish.
    ERROR             a slice failed.

`expected.json` records the state each feature is *known* to be in, so a
MISSING finding that has been triaged and attributed does not break the build
while it waits for its owner. The gate fails when reality and that file
disagree in either direction -- including a feature that starts working, which
is a change worth noticing.

MISSING is not automatically a bug in the engine. Read the entry's
`model_note` before concluding anything: a feature that legitimately cannot
fire on the chosen model (no overhang, so no overhang speed) would read MISSING
for an honest reason, and the fix is a better model, not a patch.
"""

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gcode_metrics  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
MATRIX = os.path.join(HERE, "matrix.json")
EXPECTED = os.path.join(HERE, "expected.json")
FIXTURES = os.path.join(REPO, "tests", "fixtures", "accuracy_validation")
MODELS = FIXTURES
PROFILE_ROOT = os.path.join(FIXTURES, "profiles")

PRESENT = "PRESENT"
MISSING = "MISSING"
NOT_FALSIFIABLE = "NOT-FALSIFIABLE"
ERROR = "ERROR"

PRED_RE = re.compile(r"^\s*(>=|<=|==|!=|>|<)\s*(-?[0-9.eE+]+)\s*$")


# ---------------------------------------------------------------------------
# Profiles
# ---------------------------------------------------------------------------
#
# The accuracy fixtures are pinned against the OrcaSlicer ground truth and must
# not move, so nothing here writes into them. Instead each case's profile trio
# is *flattened* -- the `inherits` chain resolved exactly the way
# `pipeline::load_profile_chain` resolves it, parent first, child overriding --
# and the matrix's overlay applied on top. The result is one self-contained
# JSON per role in a scratch directory, which is what the CLI is handed.
#
# Flattening rather than adding a child profile next to the fixtures is
# deliberate: `inherits` names a *sibling* file, so a derived profile can only
# live in the directory it derives from.


def flatten_profile(path, seen=None):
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
            raise SystemExit("reachability: %s inherits missing %s" % (path, parent_path))
        out.update(flatten_profile(parent_path, seen))
    for k, v in cfg.items():
        if k == "inherits":
            continue
        out[k] = v
    return out


def write_profiles(case, bases, overlay_key, outdir):
    """Materialise one flattened machine/process/filament trio for a case."""
    base = bases[case["base"]]
    paths = {}
    os.makedirs(outdir, exist_ok=True)
    overlay = case.get(overlay_key) or {}
    for role in ("machine", "process", "filament"):
        cfg = flatten_profile(os.path.join(PROFILE_ROOT, base[role]))
        for k, v in (overlay.get(role) or {}).items():
            cfg[k] = v
        p = os.path.join(outdir, role + ".json")
        with open(p, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(cfg, fh, indent=1)
        paths[role] = p
    return paths


# ---------------------------------------------------------------------------
# Slicing
# ---------------------------------------------------------------------------


def build_cli(skip):
    exe = os.path.join(REPO, "target", "release",
                       "slic3d.exe" if os.name == "nt" else "slic3d")
    if skip:
        if not os.path.exists(exe):
            raise SystemExit("reachability: --no-build but %s does not exist" % exe)
        return exe
    # No -j: .cargo/config.toml pins the job count for shared machines.
    r = subprocess.run(["cargo", "build", "--release", "-p", "slic3d"], cwd=REPO)
    if r.returncode != 0:
        raise SystemExit("reachability: cargo build failed")
    return exe


def slice_one(exe, case, bases, overlay_key, workdir):
    """Slice one variant. Returns (gcode_path, error_or_None)."""
    outdir = os.path.join(workdir, case["id"], overlay_key)
    profiles = write_profiles(case, bases, overlay_key, outdir)
    gcode = os.path.join(outdir, "out.gcode")
    result = os.path.join(outdir, "result.json")
    # Absolute paths throughout: a relative one is silently mis-resolved.
    cmd = [
        exe,
        "--stl", os.path.abspath(os.path.join(MODELS, case["model"])),
        "--machine", os.path.abspath(profiles["machine"]),
        "--process", os.path.abspath(profiles["process"]),
        "--filament", os.path.abspath(profiles["filament"]),
        "--json-output", os.path.abspath(result),
        "--output", os.path.abspath(gcode),
    ]
    # Multi-material cases: more objects (`extra_models`), the case's filament
    # profile loaded again as filaments 2.. (`extra_filaments`), and any further
    # CLI flags (`cli_args`: `--object-filament`, `--object-position`, `--set`).
    for model in case.get("extra_models", []):
        cmd += ["--stl", os.path.abspath(os.path.join(MODELS, model))]
    for _ in range(case.get("extra_filaments", 0)):
        cmd += ["--filament", os.path.abspath(profiles["filament"])]
    cmd += case.get("cli_args", [])
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0 or not os.path.exists(gcode):
        detail = ""
        if os.path.exists(result):
            try:
                with open(result, encoding="utf-8") as fh:
                    detail = json.load(fh).get("error") or ""
            except (OSError, ValueError):
                pass
        return None, (detail or proc.stderr.strip() or "slic3d exited %d" % proc.returncode)
    return gcode, None


# ---------------------------------------------------------------------------
# Evaluation
# ---------------------------------------------------------------------------


def predicate(expr, value):
    m = PRED_RE.match(expr)
    if not m:
        raise SystemExit("reachability: bad predicate %r (want e.g. '> 0')" % expr)
    op, rhs = m.group(1), float(m.group(2))
    return {
        ">": value > rhs,
        "<": value < rhs,
        ">=": value >= rhs,
        "<=": value <= rhs,
        "==": abs(value - rhs) < 1e-9,
        "!=": abs(value - rhs) >= 1e-9,
    }[op]


def evaluate(case, on_path, off_path):
    """-> (state, measurement string)."""
    sig = case["signature"]
    spec = sig["metric"]
    on = gcode_metrics.metric(gcode_metrics.Parsed(on_path), spec)
    off = gcode_metrics.metric(gcode_metrics.Parsed(off_path), spec)
    desc = gcode_metrics.describe(spec)
    if "ratio" in sig:
        # Relative signature: the feature changes the metric rather than
        # creating it. Undefined when the control reads zero, which is itself a
        # failure of the control.
        if off == 0.0:
            return NOT_FALSIFIABLE, "%s: on=%g off=0 (ratio undefined)" % (desc, on)
        ratio = on / off
        text = "%s: on=%g off=%g ratio=%.4f (want %s)" % (desc, on, off, ratio, sig["ratio"])
        return (PRESENT if predicate(sig["ratio"], ratio) else MISSING), text
    text = "%s: on=%g (want %s), off=%g (control wants %s)" % (
        desc, on, sig["on"], off, sig["off"])
    if not predicate(sig["off"], off):
        return NOT_FALSIFIABLE, text
    return (PRESENT if predicate(sig["on"], on) else MISSING), text


# ---------------------------------------------------------------------------
# Driver
# ---------------------------------------------------------------------------


FIX = """\
  A feature that turned MISSING is the point of this harness: something the
  profile enables no longer reaches the G-code. Do NOT relax the signature to
  make it pass. Find the caller that should invoke it -- the matrix entry names
  the module to start from -- and fix that, or, if the finding is real and
  belongs to someone else, record it:

      python tests/reachability/run_reachability.py --write-expected

  and give it a `finding` line in docs/REACHABILITY.md saying which module owes
  the fix. An expected MISSING with no written owner is not triage, it is a
  silent-ignore bug with a rubber stamp.

  A feature that turned PRESENT is good news: shrink the expected state the same
  way and move its row in docs/REACHABILITY.md into the fixed list.

  NOT-FALSIFIABLE is a defect in this harness, not in the engine: the signature
  reads the same with the feature off, so it measures nothing. Replace it."""


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--no-build", action="store_true", help="reuse target/release/slic3d")
    ap.add_argument("--write-expected", action="store_true")
    ap.add_argument("--only", help="comma-separated feature ids")
    ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--keep", metavar="DIR", help="keep slices here instead of a temp dir")
    ap.add_argument("--json", metavar="PATH", help="also dump the raw results")
    args = ap.parse_args()

    with open(MATRIX, encoding="utf-8") as fh:
        matrix = json.load(fh)
    bases, cases = matrix["bases"], matrix["features"]
    if args.only:
        want = {s.strip() for s in args.only.split(",")}
        cases = [c for c in cases if c["id"] in want]
        unknown = want - {c["id"] for c in cases}
        if unknown:
            raise SystemExit("reachability: unknown feature id(s): %s" % ", ".join(sorted(unknown)))

    exe = build_cli(args.no_build)
    workdir = args.keep or tempfile.mkdtemp(prefix="reachability-")
    if args.keep:
        os.makedirs(workdir, exist_ok=True)

    results, t0 = {}, time.time()
    try:
        for case in cases:
            on_path, err = slice_one(exe, case, bases, "on", workdir)
            off_path, err2 = (None, None) if err else slice_one(exe, case, bases, "off", workdir)
            if err or err2:
                state, text = ERROR, (err or err2)
            else:
                state, text = evaluate(case, on_path, off_path)
            results[case["id"]] = {"state": state, "measurement": text}
            mark = {PRESENT: "ok  ", MISSING: "MISS", NOT_FALSIFIABLE: "WEAK", ERROR: "ERR "}[state]
            print("%s %-26s %s" % (mark, case["id"], case["title"]))
            if args.verbose or state != PRESENT:
                print("       %s" % text)
    finally:
        if not args.keep:
            shutil.rmtree(workdir, ignore_errors=True)

    counts = {s: sum(1 for r in results.values() if r["state"] == s) for s in
              (PRESENT, MISSING, NOT_FALSIFIABLE, ERROR)}
    print("\n%d feature(s) in %.1fs: %d present, %d missing, %d not-falsifiable, %d error"
          % (len(results), time.time() - t0, counts[PRESENT], counts[MISSING],
             counts[NOT_FALSIFIABLE], counts[ERROR]))

    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump(results, fh, indent=1, sort_keys=True)

    if args.write_expected:
        # A partial run must not erase the features it did not look at.
        prev = load_expected()
        merged = dict(prev)
        merged.update({k: v["state"] for k, v in results.items()})
        with open(EXPECTED, "w", encoding="utf-8", newline="\n") as fh:
            json.dump({
                "_comment": [
                    "Reachability state of each feature, as measured by",
                    "tests/reachability/run_reachability.py against the emitted G-code.",
                    "PRESENT = the feature's signature was found on a slice that enables it.",
                    "MISSING = it was not; every MISSING needs a finding row in",
                    "docs/REACHABILITY.md naming the module that owes the fix.",
                    "Regenerate with `--write-expected` and review the diff.",
                ],
                "features": dict(sorted(merged.items())),
            }, fh, indent=1)
            fh.write("\n")
        print("expected state rewritten:", EXPECTED)
        return 0

    return gate(results, cases)


def load_expected():
    if not os.path.exists(EXPECTED):
        return {}
    with open(EXPECTED, encoding="utf-8") as fh:
        return json.load(fh)["features"]


def gate(results, cases):
    expected = load_expected()
    doc = ""
    doc_path = os.path.join(REPO, "docs", "REACHABILITY.md")
    if os.path.exists(doc_path):
        with open(doc_path, encoding="utf-8") as fh:
            doc = fh.read()

    failed = False
    changed = [(k, expected.get(k, "(not in expected.json)"), v["state"])
               for k, v in sorted(results.items())
               if expected.get(k) != v["state"]]
    if changed:
        failed = True
        print("\nFAIL: %d feature(s) changed reachability state:\n" % len(changed))
        for k, was, now in changed:
            print("    %-26s %s -> %s" % (k, was, now))
            print("        %s" % results[k]["measurement"])
        print()
        print(FIX)

    # Every accepted MISSING needs a written owner, exactly as option_audit
    # requires a written reason for every baselined key.
    ids = {c["id"] for c in cases}
    undocumented = sorted(k for k, v in expected.items()
                          if v == MISSING and k in ids and "`%s`" % k not in doc)
    if undocumented:
        failed = True
        print("\nFAIL: %d expected-MISSING feature(s) have no finding row in "
              "docs/REACHABILITY.md.\n      Accepted breakage needs a named owner; "
              "add `id` and one line.\n" % len(undocumented))
        for k in undocumented:
            print("   ", k)

    if not failed:
        n_missing = sum(1 for v in results.values() if v["state"] == MISSING)
        print("\nOK: every feature matches its expected reachability state "
              "(%d present, %d known-missing and documented)."
              % (len(results) - n_missing, n_missing))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
