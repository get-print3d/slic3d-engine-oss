"""Which modules do the tests run that a real slice never reaches?

Five subsystems in this port have been written, unit-tested, reported done and
then found never to execute: both support generators (the pipeline step that
called them was a stub), CoolingBuffer and SpiralVase (never wired into the
export chain), twelve scarf-seam options (no consumer), FillAdaptive and
Lightning (the caller never built their inputs), pressure advance (emitted only
from a structurally unreachable branch, and its test drove the function
directly so it never noticed). The shape is always the same: it compiles, its
tests are green, it does not run. A unit test cannot catch that by
construction -- it *is* the thing that makes the module look alive.

Two coverage sets over the same instrumented build answer it directly:

    T  = functions executed by `cargo test -p slic3r-core --lib`
    P  = functions executed by the real `slic3d` CLI slicing real models

`T - P` is that class of defect, almost by definition.

Run it from anywhere:

    python tools/coverage_diff.py              # full sweep, ~55 slices
    python tools/coverage_diff.py --quick      # the local smoke subset, ~20 slices
    python tools/coverage_diff.py --report     # add the per-function listing
    python tools/coverage_diff.py --reuse      # re-analyse the last collection

It writes `target/coverage-diff/{T,P}.json` (raw `llvm-cov export` output) and
compares the derived set against `tools/coverage_diff_baseline.json`, failing
non-zero on drift in either direction. See `docs/COVERAGE.md`.

Flags:
    --quick             run only the `tier: quick` corpus cases
    --reuse             skip collection, analyse the existing T.json / P.json
    --phase {t,p,both}  collect only one side (implies --reuse for the other)
    --report            print the per-function detail, not just the gate
    --json PATH         dump the full derived analysis
    --write-baseline    rewrite tools/coverage_diff_baseline.json
    --quiet             summary and gate result only
    --corpus PATH       use a different corpus file

=============================================================================
WHAT IS GATED, AND WHY IT IS NOT THE FUNCTION LIST
=============================================================================

The per-function difference is the *report*. The *gate* is coarser: a source
file with at least one function executed by the tests and **zero** functions
executed by any production slice. That is the exact shape of all five historic
defects, and it is stable -- adding a function to an already-reached module
does not move it, so the checked-in expected state does not churn on every
commit. Per-function drift is printed for a human and deliberately not gated;
gating it would fail on every new helper and the gate would be turned off
within a week.

A partially-reached module is therefore NOT a gate failure, only a line in the
report. That is a real hole: `spiral_vase.rs` would pass the gate if production
called its constructor and nothing else. `--report` prints per-file reach
percentages so a reviewer can see it; there is no threshold because any
threshold churns.

=============================================================================
HOW IT IS WRONG
=============================================================================

This technique has a real false-positive rate and pretending otherwise would
get it ignored. Measured on the first full run, roughly two thirds of the
raw T-only function list is noise. The sources, in order of size:

  1. TEST CODE ITSELF. Functions under `#[cfg(test)]` are in T by definition
     and can never be in P. They are the single largest source and they are
     filtered out structurally: `_cfg_test_ranges` brace-matches every
     `#[cfg(test)] mod ...` block in the file and drops functions whose region
     lines fall inside. Free `#[test]` functions outside such a module are
     dropped by name (`::tests::`, `_test_`) -- a weaker rule, and the reason
     the filter is not claimed to be exact.

  2. ERROR AND DEFENSIVE PATHS. `Display for SlicingError`, parse-failure
     branches, `unwrap_or_else` fallbacks. A test drives them on purpose; a
     successful slice never does. Legitimately unreached, bucket `error-path`.

  3. FEATURES THE CORPUS DOES NOT ENABLE. The biggest *avoidable* source, and
     why `tools/coverage_corpus.json` matters more than this file does. The
     accuracy fixtures are pinned to the OrcaSlicer oracle and turn nearly
     everything off; sliced alone they report most of the slicer as dead.
     Bucket `corpus-gap` means "add a case", not "delete the code".

  4. CODE THIS PORT CANNOT REACH AT ALL. Multi-material and SLA paths, GUI
     entry points, platform-specific branches. Bucket `not-applicable`.

  5. TRAIT GLUE. `Debug`, `Clone`, `PartialEq` impls a test invokes and a
     slice does not. Real, uninteresting.

Only what survives all five is bucket `unreachable`: ported, tested, and not
run by any real slice.

INVERSE SIGNAL. `P - T` is the other half and is reported too: functions a
real slice executes that no test ever touches. That is production code with no
test at all, which is a different defect with the same root cause.

MONOMORPHISATION. llvm-cov reports one entry per instantiation of a generic
function. Entries are folded by (file, demangled name) taking the maximum
count, so a generic reached in P through any instantiation counts as reached.

DEMANGLING. There is no `rustfilt` in this toolchain, so `_demangle` is a
best-effort v0 scanner: it recovers the length-prefixed identifiers and joins
them, discarding disambiguators, crate hashes and back-references. It does not
reconstruct generic arguments, and it renders `<T as Trait>::f` flattened to
`T::Trait::f`. It is used for display and for folding instantiations, never
for deciding reachability -- that comes from the file path and the counts.
"""

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
CORPUS = os.path.join(HERE, "coverage_corpus.json")
BASELINE = os.path.join(HERE, "coverage_diff_baseline.json")
WORK = os.path.join(REPO, "target", "coverage-diff")
T_JSON = os.path.join(WORK, "T.json")
P_JSON = os.path.join(WORK, "P.json")

# The test command that defines T. Deliberately the library unit tests only:
# the acceptance runners under tests/ drive the real pipeline, so folding them
# in would hide exactly the defect this tool exists to find.
TEST_ARGS = ["test", "--no-report", "-p", "slic3r-core", "--lib"]

BUCKETS = (
    "unreachable",
    "corpus-gap",
    "not-applicable",
    "error-path",
    "test-support",
)


# ---------------------------------------------------------------------------
# v0 symbol demangling (best effort -- see the module docstring)
# ---------------------------------------------------------------------------

_B62 = re.compile(r"[0-9A-Za-z]*_")
_HASH = re.compile(r"^h?[0-9a-f]{16}$")


def _demangle(sym):
    """Recover a readable `a::b::c` path from a Rust v0 (or legacy) symbol.

    The scanner only ever looks at *grammar* bytes: identifiers are
    length-prefixed and consumed whole, so a stray `s`/`B`/`C` inside a name
    can never be mistaken for a grammar token. Disambiguators (`s<b62>_`),
    crate hashes (`Cs<b62>_`) and back-references (`B<b62>_`) are skipped.
    """
    if sym.startswith("_ZN") or sym.startswith("ZN"):  # legacy mangling
        parts = re.findall(r"(\d+)([A-Za-z0-9_$.]+?)(?=\d|E|$)", sym)
        out = [p[1] for p in parts if not _HASH.match(p[1])]
        return "::".join(out) if out else sym
    s = sym[2:] if sym.startswith("_R") else sym
    out = []
    i, n = 0, len(s)
    while i < n:
        c = s[i]
        if c.isdigit():
            j = i
            while j < n and s[j].isdigit():
                j += 1
            length = int(s[i:j])
            if j < n and s[j] == "_":  # ident starting with `_` or a digit
                j += 1
            ident = s[j : j + length]
            i = j + length
            if ident and not _HASH.match(ident):
                out.append(ident)
        elif c in "sB":
            m = _B62.match(s, i + 1)
            i = m.end() if m else i + 1
        else:
            i += 1
    return "::".join(out) if out else sym


# ---------------------------------------------------------------------------
# `#[cfg(test)]` detection
# ---------------------------------------------------------------------------

_CFG_TEST = re.compile(r"^\s*#\[cfg\(test\)\]")
# A module path segment that names a test module. `tests_foo` is in here
# because it was not, and the omission cost an agent a failed gate: a new test
# file named `tests_fill_base.rs` had its 50 test functions counted as
# production code the slices never reach, which is exactly the signature this
# tool exists to report. The `#[cfg(test)]` scan above does not save you there
# -- a whole file included as `mod tests_fill_base;` carries the attribute at
# the `mod` line in its *parent*, not in itself.
_TEST_NAME = re.compile(r"(^|::)(tests?(_[a-z_]+)?|proptest)(::|$)")


def _cfg_test_ranges(path):
    """Inclusive `(first, last)` line ranges of every `#[cfg(test)]` item.

    Brace matching, not indentation: the file is scanned for the attribute and
    then for the opening brace of the item it applies to, counting braces to
    the close. Braces inside string and char literals and inside `//` and
    `/* */` comments are skipped, because `mod tests` bodies are full of them.
    """
    try:
        with open(path, encoding="utf-8", errors="replace") as fh:
            lines = fh.readlines()
    except OSError:
        return []
    ranges = []
    i = 0
    while i < len(lines):
        if not _CFG_TEST.match(lines[i]):
            i += 1
            continue
        start = i
        depth = 0
        opened = False
        j = i
        while j < len(lines):
            depth += _net_braces(lines[j])
            if not opened and depth > 0:
                opened = True
            if opened and depth <= 0:
                break
            j += 1
        ranges.append((start + 1, min(j, len(lines) - 1) + 1))
        i = j + 1
    return ranges


def _net_braces(line):
    """`{` minus `}` on one line, ignoring comments and string/char literals."""
    depth = 0
    k = 0
    n = len(line)
    while k < n:
        c = line[k]
        if c == "/" and k + 1 < n and line[k + 1] == "/":
            break
        if c == "/" and k + 1 < n and line[k + 1] == "*":
            end = line.find("*/", k + 2)
            if end < 0:
                break
            k = end + 2
            continue
        if c == '"':
            k += 1
            while k < n:
                if line[k] == "\\":
                    k += 2
                    continue
                if line[k] == '"':
                    break
                k += 1
        elif c == "'":
            # A lifetime (`'a`) is not a literal; a char literal closes.
            end = line.find("'", k + 1)
            if end >= 0 and end - k <= 4:
                k = end
        elif c == "{":
            depth += 1
        elif c == "}":
            depth -= 1
        k += 1
    return depth


# ---------------------------------------------------------------------------
# Report loading
# ---------------------------------------------------------------------------


def _short(rel):
    return rel.replace("crates/slic3r-core/src/", "").replace("crates/", "")


def _rel(path):
    try:
        return os.path.relpath(path, REPO).replace(os.sep, "/")
    except ValueError:
        return path.replace(os.sep, "/")


def load_report(path, cfg_test_cache):
    """`{(file, name): count}` for every non-test function in workspace source.

    Instantiations of the same generic are folded with `max`, so a function
    reached through any instantiation counts as reached.
    """
    with open(path, encoding="utf-8") as fh:
        data = json.load(fh)
    out = {}
    for block in data["data"]:
        for fn in block.get("functions", []):
            files = fn.get("filenames") or []
            if not files:
                continue
            rel = _rel(files[0])
            if "/src/" not in rel or not rel.startswith("crates/"):
                continue
            if rel not in cfg_test_cache:
                cfg_test_cache[rel] = _cfg_test_ranges(files[0])
            line = min((r[0] for r in fn.get("regions", [])), default=0)
            if any(a <= line <= b for a, b in cfg_test_cache[rel]):
                continue
            name = _demangle(fn["name"])
            if _TEST_NAME.search(name):
                continue
            key = (rel, name)
            count = int(fn.get("count", 0))
            if count > out.get(key, -1):
                out[key] = count
    return out


# ---------------------------------------------------------------------------
# Collection
# ---------------------------------------------------------------------------


REACHABILITY_MATRIX = os.path.join(REPO, "tests", "reachability", "matrix.json")


def load_corpus(path, with_reachability=True):
    """The corpus, plus every `on` config from the sibling reachability matrix.

    `tests/reachability/matrix.json` is a sibling agent's feature matrix: for
    each feature it carries the profile overrides that turn it ON and a G-code
    signature proving it ran. Those overrides are exactly what P needs, and the
    two must not drift, so they are consumed here rather than copied. Its
    `bases` name a single leaf profile per role and rely on `inherits`, which
    `_load_chain` resolves.

    Cases from the matrix enter the `full` tier: the CI subset is this repo's
    own corpus, which is chosen to cover whole modules rather than to prove one
    feature at a time. Duplicate ids are suffixed, never dropped.
    """
    with open(path, encoding="utf-8") as fh:
        corpus = json.load(fh)
    corpus.setdefault("profile_root", "tests/fixtures/accuracy_validation/profiles")
    corpus.setdefault("model_root", "tests/fixtures/accuracy_validation")
    corpus.setdefault("chains", {})
    corpus.setdefault("cases", [])

    if not with_reachability or not os.path.exists(REACHABILITY_MATRIX):
        corpus["reachability_cases"] = 0
        return corpus
    with open(REACHABILITY_MATRIX, encoding="utf-8") as fh:
        matrix = json.load(fh)
    taken = {c["id"] for c in corpus["cases"]}
    added = 0
    for name, base in matrix.get("bases", {}).items():
        corpus["chains"].setdefault("reach_" + name, base)
    for feature in matrix.get("features", []):
        cid = "reach_" + feature["id"]
        if cid in taken:
            cid += "_2"
        taken.add(cid)
        case = {
            "id": cid,
            "tier": "full",
            "chain": "reach_" + feature["base"],
            "model": feature["model"],
            "targets": [feature.get("module", "")],
            "why": "from tests/reachability/matrix.json: " + feature.get("title", ""),
        }
        case.update(feature.get("on", {}))
        corpus["cases"].append(case)
        added += 1
    corpus["reachability_cases"] = added
    return corpus


def expand_sweeps(cases):
    """`sweep: {section: {key: [v1, v2]}}` becomes one case per value.

    Sixteen of the infill patterns differ only in which `Fill*` implementation
    the dispatcher picks, and spelling sixteen near-identical cases out would
    bury the corpus. Each expansion keeps the parent's other overrides.
    """
    out = []
    for case in cases:
        sweep = case.get("sweep")
        if not sweep:
            out.append(case)
            continue
        section, table = next(iter(sweep.items()))
        key, values = next(iter(table.items()))
        for value in values:
            clone = {k: v for k, v in case.items() if k != "sweep"}
            clone["id"] = "%s_%s" % (case["id"], re.sub(r"[^a-z0-9]+", "_", str(value).lower()))
            clone[section] = dict(clone.get(section, {}))
            clone[section][key] = value
            out.append(clone)
    return out


def _run(args, **kw):
    print("  $", " ".join(args[:6]), "..." if len(args) > 6 else "")
    return subprocess.run(args, cwd=REPO, **kw)


def collect_t():
    os.makedirs(WORK, exist_ok=True)
    _run(["cargo", "llvm-cov", "clean", "--workspace"], check=True)
    t0 = time.time()
    _run(["cargo", "llvm-cov"] + TEST_ARGS, check=True)
    print("  T: test suite ran in %.0fs" % (time.time() - t0))
    _run(
        ["cargo", "llvm-cov", "report", "--json", "--output-path", T_JSON],
        check=True,
        stdout=subprocess.DEVNULL,
    )


def _flatten(path, seen=None):
    """One profile with its whole `inherits` chain resolved, parent first."""
    seen = seen if seen is not None else set()
    real = os.path.realpath(path)
    if real in seen:
        return {}
    seen.add(real)
    with open(path, encoding="utf-8") as fh:
        cfg = json.load(fh)
    parent = cfg.get("inherits")
    merged = {}
    if parent:
        parent_path = os.path.join(os.path.dirname(path), parent + ".json")
        if not os.path.exists(parent_path):
            sys.exit("coverage_diff: %s inherits missing %s" % (path, parent_path))
        merged.update(_flatten(parent_path, seen))
    merged.update(cfg)
    return merged


def _load_chain(root, files):
    """Flatten a profile stack, parent first, into one dict of key -> value.

    `files` is either an explicit parent-first list (this repo's corpus spells
    the stack out) or a single leaf whose `inherits` chain is followed here.
    Both are flattened in Python rather than left to the pipeline, because
    `inherits` names a *sibling* file: an override leaf would have to be
    written next to the fixture it inherits from, and nothing may be written
    into tests/fixtures/accuracy_validation.
    """
    if isinstance(files, str):
        files = [files]
    merged = {}
    for rel in files:
        merged.update(_flatten(os.path.join(root, rel)))
    return merged


# Preset bookkeeping the slicer has no use for; `inherits` in particular must
# go, or the flattened profile would send the pipeline back to a sibling that
# is not there.
_DROP_KEYS = ("inherits", "from", "setting_id", "instantiation", "compatible_printers")


def materialize(corpus, case, outdir):
    """Write this case's machine, process and filament profiles into `outdir`.

    `paths["filaments"]` is a list, one entry per `--filament`. A case's
    `filaments` key is a list of per-filament override dicts and so gives a
    multi-filament run -- the wipe tower, the tool changes and the
    colour-derived flush matrix are reachable no other way; the singular
    `filament` key is the one-filament spelling every other case uses. Both
    filaments come off the chain's own filament stack, because a chain names one
    machine whose filaments are all loaded from the same vendor tree.
    """
    root = os.path.join(REPO, corpus["profile_root"])
    chain = corpus["chains"][case["chain"]]

    def write(kind, cfg, suffix=""):
        for k in _DROP_KEYS:
            cfg.pop(k, None)
        path = os.path.join(outdir, "%s_%s%s.json" % (case["id"], kind, suffix))
        with open(path, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(cfg, fh, indent=1)
        return path

    paths = {}
    for kind in ("machine", "process"):
        cfg = _load_chain(root, chain[kind])
        cfg.update(case.get(kind, {}))
        paths[kind] = write(kind, cfg)

    overrides = case.get("filaments") or [case.get("filament", {})]
    paths["filaments"] = []
    for i, override in enumerate(overrides):
        cfg = _load_chain(root, chain["filament"])
        cfg.update(override)
        paths["filaments"].append(write("filament", cfg, "" if i == 0 else str(i + 1)))
    return paths


def collect_p(corpus, quick):
    os.makedirs(WORK, exist_ok=True)
    prof = os.path.join(WORK, "profiles")
    if os.path.isdir(prof):
        shutil.rmtree(prof)
    os.makedirs(prof)
    _run(["cargo", "llvm-cov", "clean", "--profraw-only"], check=True)

    cases = expand_sweeps(
        [c for c in corpus["cases"] if not quick or c.get("tier") == "quick"]
    )
    model_root = os.path.join(REPO, corpus["model_root"])

    def model_path(name):
        # A bare filename lives in the corpus's model_root; anything with a
        # separator is repo-relative, which is how the non-STL loaders get
        # reached (their fixtures live in tests/fixtures/models).
        if "/" in name:
            return os.path.join(REPO, name)
        return os.path.join(model_root, name)

    def model_args(case):
        # `models` is the multi-object spelling; `model` the one-object one.
        names = case.get("models") or [case["model"]]
        args = []
        for name in names:
            args += ["--stl", model_path(name)]
        return args

    def placement_args(case):
        # Object-to-filament assignment and bed placement stand in for
        # OrcaSlicer's `arrange`, which is GUI code and not ported; `set` is
        # the post-merge override channel, needed for the per-filament vectors
        # a two-filament config carries (`filament_colour`) and for anything a
        # profile file cannot express.
        args = []
        for n in case.get("object_filaments", []):
            args += ["--object-filament", str(n)]
        for xy in case.get("object_positions", []):
            args += ["--object-position", xy]
        for key, value in sorted((case.get("set") or {}).items()):
            args += ["--set", "%s=%s" % (key, value)]
        return args

    failures = []
    for idx, case in enumerate(cases, 1):
        paths = materialize(corpus, case, prof)
        result_json = os.path.join(prof, case["id"] + "_result.json")
        gcode = os.path.join(prof, case["id"] + ".gcode")
        filament_args = []
        for path in paths["filaments"]:
            filament_args += ["--filament", path]
        t0 = time.time()
        proc = _run(
            [
                "cargo", "llvm-cov", "run", "--no-report", "-p", "slic3d",
                "--bin", "slic3d", "--",
            ]
            + model_args(case)
            + [
                "--machine", paths["machine"],
                "--process", paths["process"],
            ]
            + filament_args
            + placement_args(case)
            + [
                "--json-output", result_json,
                "--output", gcode,
            ],
            capture_output=True,
            text=True,
        )
        ok = proc.returncode == 0
        detail = ""
        if os.path.exists(result_json):
            with open(result_json, encoding="utf-8") as fh:
                res = json.load(fh)
            ok = ok and res.get("success", False)
            detail = res.get("error") or "%d layers" % res.get("layer_count", 0)
        else:
            detail = (proc.stderr or "").strip().splitlines()[-1:] or ["no result"]
            detail = detail[0]
        print(
            "  P %2d/%d %-28s %-4s %5.0fs  %s"
            % (idx, len(cases), case["id"], "ok" if ok else "FAIL", time.time() - t0, detail[:70])
        )
        if not ok:
            failures.append((case["id"], detail))
    _run(
        ["cargo", "llvm-cov", "report", "--json", "--output-path", P_JSON],
        check=True,
        stdout=subprocess.DEVNULL,
    )
    return cases, failures


# ---------------------------------------------------------------------------
# Analysis
# ---------------------------------------------------------------------------


def analyse(t_cov, p_cov):
    files = {}
    for key in set(t_cov) | set(p_cov):
        rel, name = key
        f = files.setdefault(rel, {"t": 0, "p": 0, "total": 0, "t_only": [], "p_only": []})
        f["total"] += 1
        in_t = t_cov.get(key, 0) > 0
        in_p = p_cov.get(key, 0) > 0
        f["t"] += in_t
        f["p"] += in_p
        if in_t and not in_p:
            f["t_only"].append(name)
        if in_p and not in_t:
            f["p_only"].append(name)
    for f in files.values():
        f["t_only"].sort()
        f["p_only"].sort()
    # A module is "dead in production" when the tests reach it and no slice
    # does. That is the gated set; see the module docstring.
    dead = sorted(r for r, f in files.items() if f["t"] > 0 and f["p"] == 0)
    untested = sorted(r for r, f in files.items() if f["p"] > 0 and f["t"] == 0)
    return files, dead, untested


def dead_namespaces(t_cov, p_cov):
    """Types and inner modules the tests exercise and no slice does.

    The file-level gate misses the case that matters most: a *type* with no
    production caller living in a file that is otherwise alive. `BridgeDetector`
    is the worked example -- nine tested methods, no caller anywhere outside its
    own module, sitting in `bridge_detector.rs` next to a free function that the
    perimeter generator does call, so the file looks reached.

    Grouping by the demangled path minus its last segment gives that unit. It
    is reported, never gated: the set runs to ~180 entries, most of them fill
    implementations the corpus does not select and upstream helpers ported for
    completeness, and a 180-line expected state nobody can review is worse than
    no gate at all.
    """
    ns = {}
    for key in set(t_cov) | set(p_cov):
        rel, name = key
        parts = name.split("::")
        group = "::".join(parts[:-1]) if len(parts) > 1 else name
        row = ns.setdefault((rel, group), {"t": 0, "p": 0, "total": 0})
        row["total"] += 1
        row["t"] += t_cov.get(key, 0) > 0
        row["p"] += p_cov.get(key, 0) > 0
    return sorted(
        ((rel, g, r) for (rel, g), r in ns.items() if r["t"] > 0 and r["p"] == 0),
        key=lambda x: (-x[2]["t"], x[1]),
    )


def load_baseline():
    if not os.path.exists(BASELINE):
        return {}
    with open(BASELINE, encoding="utf-8") as fh:
        return json.load(fh)["dead_in_production"]


def write_baseline(dead, previous, files):
    out = {}
    for rel in dead:
        out[rel] = previous.get(
            rel,
            {"bucket": "UNCLASSIFIED", "why": "", "t_only": files[rel]["t"]},
        )
        out[rel]["t_only"] = files[rel]["t"]
    with open(BASELINE, "w", encoding="utf-8", newline="\n") as fh:
        json.dump(
            {
                "_comment": [
                    "Source files whose functions the test suite executes and no real",
                    "`slic3d` slice ever does, as found by tools/coverage_diff.py.",
                    "Every entry needs a bucket and a one-line reason; an entry with",
                    "bucket `unreachable` is an open defect, not accepted debt, and its",
                    "`why` must name the ticket or the module owner.",
                    "Regenerate with `python tools/coverage_diff.py --write-baseline`",
                    "and review the diff. Buckets: " + ", ".join(BUCKETS),
                    "`t_only` is the count of test-reached functions in the file at the",
                    "time the entry was written -- context for a reviewer, not gated.",
                ],
                "dead_in_production": out,
            },
            fh,
            indent=1,
        )
        fh.write("\n")
    return out


FIX_NEW = """\
  A module the tests exercise and no slice reaches is the defect this gate
  exists to catch: ported, green, never run. Either wire it -- find the caller
  that should reach it and make a real slice execute it -- or record why it
  cannot be reached:

      python tools/coverage_diff.py --write-baseline

  then set each new entry's bucket in tools/coverage_diff_baseline.json to one
  of {buckets} and write the one-line reason. If the reason is "the corpus does
  not turn that feature on", the fix is a case in tools/coverage_corpus.json,
  not a baseline entry."""

FIX_GONE = """\
  Good news: a real slice now reaches these. Shrink the baseline so it stays
  honest:

      python tools/coverage_diff.py --write-baseline"""


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--reuse", action="store_true")
    ap.add_argument("--phase", choices=("t", "p", "both"), default="both")
    ap.add_argument("--report", action="store_true")
    ap.add_argument("--json", metavar="PATH")
    ap.add_argument("--write-baseline", action="store_true")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--corpus", default=CORPUS)
    ap.add_argument(
        "--with-reachability",
        action="store_true",
        help="also slice every `on` config from tests/reachability/matrix.json. "
        "Widens P, so it can only shrink the report; the 'now reached' half of "
        "the gate is downgraded to a warning, because that file is not ours.",
    )
    args = ap.parse_args()

    corpus = load_corpus(args.corpus, args.with_reachability)
    if corpus.get("reachability_cases"):
        print(
            "corpus: %d cases (+%d from tests/reachability/matrix.json)"
            % (len(corpus["cases"]), corpus["reachability_cases"])
        )

    cases, failures = None, []
    if not args.reuse:
        if args.phase in ("t", "both"):
            collect_t()
        if args.phase in ("p", "both"):
            cases, failures = collect_p(corpus, args.quick)
    for path in (T_JSON, P_JSON):
        if not os.path.exists(path):
            sys.exit("coverage_diff: %s missing; run without --reuse first" % path)

    cache = {}
    t_cov = load_report(T_JSON, cache)
    p_cov = load_report(P_JSON, cache)
    files, dead, untested = analyse(t_cov, p_cov)

    t_hit = sum(1 for v in t_cov.values() if v > 0)
    p_hit = sum(1 for v in p_cov.values() if v > 0)
    t_only = sum(1 for k, v in t_cov.items() if v > 0 and p_cov.get(k, 0) == 0)
    p_only = sum(1 for k, v in p_cov.items() if v > 0 and t_cov.get(k, 0) == 0)

    print()
    print("functions in build :", len(set(t_cov) | set(p_cov)))
    print("T (tests)          :", t_hit)
    print("P (real slices)    :", p_hit)
    print("T - P              :", t_only)
    print("P - T              :", p_only, "(production code with no test)")
    print("files dead in P    :", len(dead))
    print("files untested     :", len(untested))
    if failures:
        print()
        print("WARNING: %d corpus case(s) failed to slice; P is understated:" % len(failures))
        for cid, why in failures:
            print("   %-28s %s" % (cid, why[:90]))

    if args.report:
        print("\n-- files the tests reach and no slice does --")
        for rel in dead:
            f = files[rel]
            print("  %-58s %d fn" % (rel, f["t"]))
            for name in f["t_only"][:8]:
                print("        ", name)
            if len(f["t_only"]) > 8:
                print("         ... %d more" % (len(f["t_only"]) - 8))
        print("\n-- types the tests exercise and no slice does (NOT gated) --")
        ns = dead_namespaces(t_cov, p_cov)
        print("   %d of them; the 25 largest:" % len(ns))
        for rel, group, row in ns[:25]:
            print(
                "  %3d fn  %-46s %s"
                % (row["t"], group.replace("slic3r_core::", ""), _short(rel))
            )

        print("\n-- partially reached: T-only functions in a live module --")
        rows = [
            (len(f["t_only"]), rel, f)
            for rel, f in files.items()
            if f["p"] > 0 and f["t_only"]
        ]
        for _, rel, f in sorted(rows, reverse=True)[:30]:
            print(
                "  %-58s %3d/%3d reached in P, %3d T-only"
                % (rel, f["p"], f["total"], len(f["t_only"]))
            )
        print("\n-- production code no test touches --")
        for rel in untested:
            print("  %-58s %d fn" % (rel, files[rel]["p"]))
        rows = [
            (len(f["p_only"]), rel, f) for rel, f in files.items() if f["t"] > 0 and f["p_only"]
        ]
        for _, rel, f in sorted(rows, reverse=True)[:20]:
            print("  %-58s %3d P-only fn" % (rel, len(f["p_only"])))

    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump(
                {
                    "totals": {
                        "t": t_hit,
                        "p": p_hit,
                        "t_minus_p": t_only,
                        "p_minus_t": p_only,
                    },
                    "dead_in_production": dead,
                    "untested_in_tests": untested,
                    "files": files,
                },
                fh,
                indent=1,
            )

    previous = load_baseline()
    if args.write_baseline:
        if args.quick or corpus.get("reachability_cases"):
            sys.exit(
                "coverage_diff: refusing to write the baseline from a corpus that is\n"
                "  not the gated one. Re-run with neither --quick nor "
                "--with-reachability."
            )
        out = write_baseline(dead, previous, files)
        print("\nbaseline rewritten:", BASELINE, "(%d files)" % len(out))
        todo = [k for k, v in out.items() if v["bucket"] == "UNCLASSIFIED"]
        if todo:
            print("  %d entr(ies) still UNCLASSIFIED:" % len(todo))
            for k in todo:
                print("   ", k)
        return 0

    added = sorted(set(dead) - set(previous))
    removed = sorted(set(previous) - set(dead))
    unclassified = sorted(k for k, v in previous.items() if v.get("bucket") not in BUCKETS)
    unexplained = sorted(k for k, v in previous.items() if not v.get("why"))

    # Both halves of the gate are one-sided, and each relaxation below is the
    # direction in which the corpus in use cannot give a truthful answer.
    # `--quick` slices a subset, so P is narrower and a module can look newly
    # dead when it is only unexercised. `--with-reachability` slices more, so P
    # is wider and a baselined module can look newly alive on the strength of a
    # file this tool does not own. CI runs neither: the full corpus, ours only.
    added_is_fatal = not args.quick
    removed_is_fatal = not corpus.get("reachability_cases")

    failed = False
    if added:
        failed = failed or added_is_fatal
        print("\n%s: %d module(s) are exercised by the tests and by no real"
              % ("FAIL" if added_is_fatal else "WARN", len(added)))
        print("      slice, and are not in the accepted baseline:\n")
        for k in added:
            print("    %-56s %d test-reached fn" % (k, files[k]["t"]))
        if not added_is_fatal:
            print("\n  Not fatal: --quick slices a subset of the corpus, so this may be\n"
                  "  nothing worse than a case the subset leaves out. Re-run in full.")
        else:
            print()
            print(FIX_NEW.format(buckets=", ".join(BUCKETS)))
    if removed:
        failed = failed or removed_is_fatal
        print("\n%s: %d baselined module(s) are now reached by a real slice:\n"
              % ("FAIL" if removed_is_fatal else "WARN", len(removed)))
        for k in removed:
            print("   ", k)
        if not removed_is_fatal:
            print("\n  Not fatal: --with-reachability widened P with cases from\n"
                  "  tests/reachability/matrix.json. Confirm without it before editing\n"
                  "  the baseline, or the baseline starts depending on that file.")
        else:
            print()
            print(FIX_GONE)
    if unclassified:
        failed = True
        print("\nFAIL: %d baseline entr(ies) have no bucket. Use one of %s.\n" % (
            len(unclassified), ", ".join(BUCKETS)))
        for k in unclassified:
            print("   ", k)
    if unexplained:
        failed = True
        print("\nFAIL: %d baseline entr(ies) have an empty `why`. Accepted debt\n"
              "      needs a written reason.\n" % len(unexplained))
        for k in unexplained:
            print("   ", k)
    if failures:
        failed = True
        print("\nFAIL: the corpus did not slice cleanly, so P is not trustworthy.")

    if failed:
        return 1
    if added or removed:
        print(
            "\nNOT GATED: the warnings above are the half of the gate this corpus "
            "cannot\n           answer. Re-run without --quick / --with-reachability "
            "to decide."
        )
        return 0
    print("\nOK: every module the tests reach is also reached by a real slice, "
          "except\n    the %d baselined and documented." % len(previous))
    return 0


if __name__ == "__main__":
    sys.exit(main())
