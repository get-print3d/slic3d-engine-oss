"""Which PrintConfig options does anything outside the config module actually read?

An option can be defined, parsed, validated and listed for step invalidation and
still never be consulted by a single line of slicing code. That produces output
that looks plausible and silently ignores the user's setting. This finds them.

Run it with no arguments from anywhere:

    python tools/option_audit.py

It derives the option keys from `crates/slic3r-core/src/print_config/defs.rs`,
greps the rest of the workspace for each one, and compares the unconsumed set
against the checked-in baseline `tools/option_audit_baseline.json`. It exits
non-zero when the two differ, in either direction. See `docs/OPTIONS.md` for the
classification of every baselined key.

Flags:
    --write-baseline    rewrite the baseline from the current tree (review the
                        diff; every added key needs a row in docs/OPTIONS.md)
    --json PATH         also dump the raw classification to PATH
    --quiet             suppress the per-key listings, keep the summary

=============================================================================
HOW IT DECIDES, AND WHERE IT IS WRONG
=============================================================================

For each option key K the tool looks, in every `.rs` file of the workspace
outside the config module, for either

  * the *accessor* pattern  `\\bK\\s*\\(`   -- a call such as `config.gcode_comments()`
    or a struct field/method declaration of the same name, or
  * the *literal* pattern   `"K"`          -- a quoted key, e.g. `opt_float("layer_height")`
    or a match arm in a key dispatch table.

A hit in any file other than the two step-invalidation key lists counts as
"consumed". A hit only in those lists counts as "invalidation-only": the key is
diffed to decide which slicing step to re-run, which is not evidence that its
value changes any output.

This is a grep. It is deliberately cheap and it is not sound in either
direction. The known failure modes, in full:

FALSE POSITIVES -- reported consumed, actually ignored
  1. Name collision. The accessor pattern matches any identifier followed by
     `(`, so an unrelated free function, method, macro or tuple-struct
     constructor with the same name as an option counts as a hit. Short generic
     keys (`top_surface_pattern`, `wall_generator`, `layer_height`) are the
     exposed ones; a key such as `filament_ramming_parameters` is safe by virtue
     of being unmistakable.
  2. Declaration, not use. A key mirrored as a `pub` field in a local settings
     struct (`gcode/gcode_processor/config.rs` mirrors the whole machine-limits
     block) matches the accessor pattern at its declaration even if nothing ever
     reads the field.
  3. Quoted in prose or in a fixture. The literal pattern matches inside doc
     comments, `//` comments, test fixture strings, error messages and
     `PlaceholderParser`'s variable tables.
  4. Parsed but discarded. A match arm that reads the key into a struct that is
     then never consulted counts as a hit. The tool cannot see data flow.

FALSE NEGATIVES -- reported unconsumed, actually read
  5. Runtime-built key names. A key whose name is only ever assembled with
     `format!` at the call site (the `machine_max_*_{axis}` families are defined
     that way) can look unreferenced.
  6. Aliases. `print_config_def` carries alias keys (`perimeter_feed_rate` for
     `outer_wall_speed`); code reading the alias does not mention the canonical
     key.
  7. Macro-generated access. A key read only through a macro that pastes the
     identifier, or through a re-export under a different name, is invisible to
     both patterns.
  8. Whole-config consumers. Code that serialises or iterates the entire config
     (`PrintRegion::config_hash`, the G-code header writer) genuinely reads every
     key without naming any of them. Those consumers are not evidence that the
     *slicer* honours the setting, which is why this tool ignores them, but it
     means "consumed" here means "named somewhere", not "honoured".

Consequence: treat the counts as a tripwire, not a measurement. A key moving
into the unconsumed set is always worth a look; a key sitting in the consumed
set is not proof the setting works. Every classification in `docs/OPTIONS.md`
was checked against the upstream source by hand, not taken from this output.
"""

import argparse
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
CRATES = os.path.join(REPO, "crates")
CORE_SRC = os.path.join(CRATES, "slic3r-core", "src")
DEFS = os.path.join(CORE_SRC, "print_config", "defs.rs")
BASELINE = os.path.join(HERE, "option_audit_baseline.json")
OPTIONS_DOC = os.path.join(REPO, "docs", "OPTIONS.md")

# The option table and the config machinery define the options; they do not consume them.
EXCL_DIRS = ("print_config",)
EXCL_ROOT_FILES = {"config.rs"}
# ...with one exception. `print_config/enums.rs` is not only definitions: it holds the
# two key-*mapping* helpers `BedType::bed_temp_key` / `bed_temp_1st_layer_key`, the
# port of upstream's `get_bed_temp_key()`. `gcode/export.rs` calls them and looks the
# returned name up in the config, so the twelve `*_plate_temp*` options really are
# consumed and naming them there is the only place they appear. Excluding the whole
# module reported all twelve as unread, which was simply wrong.
# The cost of including the file is one known false positive, `brim_ears`: the string
# is `BrimType`'s enum *value* for `brim_type`, and it collides with a separate boolean
# option of the same name that upstream itself never reads. See docs/OPTIONS.md.
INCL_CONFIG_FILES = {"print_config/enums.rs"}
# These two only name keys in string lists to drive step invalidation / diffing.
# Appearing there is not evidence that the value changes any output.
LIST_ONLY = {"print_object/invalidate.rs", "print/apply.rs"}

# Options consumed through a key name built or looked up at RUNTIME, which a textual
# scan cannot see at all. Naming them here is not a way of making the number smaller:
# each entry has to cite the consuming call site, and the entry is wrong the moment
# that call site stops reading the key.
#
# This is the tool's worst blind spot, so it is worth being explicit about how it
# bites. The sixteen `filament_*` retract overrides below spent an entire wave listed
# as the largest unwired gap on the page, on the strength of this scan reporting zero
# references. They were genuinely unwired at the time -- but once
# `compute_filament_override_value` landed and consumed them through
# `print_config_def().extruder_retract_keys()`, the scan still reported zero, because
# the keys are never named in slicing code. A heuristic that cannot tell "not wired"
# from "wired through a table" has to say so rather than pick one.
DYNAMIC_CONSUMERS = {
    # print/apply.rs::compute_filament_override_value folds each of these into the
    # printer's matching retract option, iterating extruder_retract_keys() rather than
    # naming any of them. Upstream: PrintConfig.cpp compute_filament_override_value.
    "filament_retraction_length": "apply.rs compute_filament_override_value",
    "filament_retraction_speed": "apply.rs compute_filament_override_value",
    "filament_deretraction_speed": "apply.rs compute_filament_override_value",
    "filament_retraction_minimum_travel": "apply.rs compute_filament_override_value",
    "filament_z_hop": "apply.rs compute_filament_override_value",
    "filament_z_hop_types": "apply.rs compute_filament_override_value",
    "filament_retract_lift_above": "apply.rs compute_filament_override_value",
    "filament_retract_lift_below": "apply.rs compute_filament_override_value",
    "filament_retract_lift_enforce": "apply.rs compute_filament_override_value",
    "filament_retract_restart_extra": "apply.rs compute_filament_override_value",
    "filament_retract_before_wipe": "apply.rs compute_filament_override_value",
    "filament_retract_when_changing_layer": "apply.rs compute_filament_override_value",
    "filament_wipe": "apply.rs compute_filament_override_value",
    "filament_wipe_distance": "apply.rs compute_filament_override_value",
    "filament_long_retractions_when_cut": "apply.rs compute_filament_override_value",
    "filament_retraction_distances_when_cut": "apply.rs compute_filament_override_value",
}

BUCKETS = (
    "not-applicable",
    "gcode-text-only",
    "unwired-affects-output",
)


# ---------------------------------------------------------------------------
# Key extraction
# ---------------------------------------------------------------------------

# `def.add("key", T::Type)` / `def.add_nullable("key", T::Type)`.
ADD_LITERAL = re.compile(r"\bdef\.add(?:_nullable)?\(\s*\"([A-Za-z0-9_]+)\"")
# `def.add(&format!("machine_max_speed_{}", axis.name), ...)`, one key per axis.
ADD_FORMATTED = re.compile(r"\bdef\.add\(&format!\(\s*\"([A-Za-z0-9_]+)\{\}\"")
AXES = ("x", "y", "z", "e")
# The one `const` array whose entries are added in a loop, at the bottom of defs.rs.
OVERRIDE_KEYS = re.compile(
    r"pub const FILAMENT_EXTRUDER_OVERRIDE_KEYS: &\[&str\] = &\[(.*?)\];", re.S
)


def extract_keys(defs_path=DEFS):
    """Every key `init_common_params` + `init_fff_params` adds, read from the source.

    Three declaration forms exist and all three are handled: the plain string
    literal, the three `format!`-built machine-limit families (one key per axis),
    and the `filament_` retract overrides declared as a `const` list and added in
    a loop. A fourth form would silently shrink this set, so the total is printed
    in the summary and a collapse below 500 keys is a hard error.
    """
    with open(defs_path, encoding="utf-8") as fh:
        text = fh.read()
    keys = set(ADD_LITERAL.findall(text))

    for prefix in ADD_FORMATTED.findall(text):
        for axis in AXES:
            keys.add(prefix + axis)

    block = OVERRIDE_KEYS.search(text)
    if not block:
        sys.exit("option_audit: FILAMENT_EXTRUDER_OVERRIDE_KEYS not found in defs.rs")
    keys.update(re.findall(r"\"([A-Za-z0-9_]+)\"", block.group(1)))

    if len(keys) < 500:
        sys.exit(
            "option_audit: only %d keys extracted from defs.rs; the declaration "
            "form has probably changed and the audit would be meaningless" % len(keys)
        )
    return sorted(keys)


# ---------------------------------------------------------------------------
# Scan
# ---------------------------------------------------------------------------


def load_blobs():
    """Every `.rs` file in the workspace that could plausibly consume an option."""
    blobs = {}
    for crate in sorted(os.listdir(CRATES)):
        src = os.path.join(CRATES, crate, "src")
        if not os.path.isdir(src):
            continue
        is_core = crate == "slic3r-core"
        for dirpath, _dirnames, filenames in os.walk(src):
            rel_dir = os.path.relpath(dirpath, src).replace(os.sep, "/")
            excluded_dir = is_core and any(
                rel_dir == d or rel_dir.startswith(d + "/") for d in EXCL_DIRS
            )
            for fn in filenames:
                if not fn.endswith(".rs"):
                    continue
                rel = os.path.relpath(os.path.join(dirpath, fn), src)
                rel = rel.replace(os.sep, "/")
                if excluded_dir and rel not in INCL_CONFIG_FILES:
                    continue
                if is_core and rel_dir == "." and fn in EXCL_ROOT_FILES:
                    continue
                name = rel if is_core else crate + "::" + rel
                path = os.path.join(dirpath, fn)
                with open(path, encoding="utf-8", errors="replace") as fh:
                    blobs[name] = fh.read()
    return blobs


def classify(keys, blobs):
    consumed, listed_only, never = [], [], []
    for key in keys:
        # A key read through a runtime-built name is invisible to the scan below, so
        # it has to be declared. See DYNAMIC_CONSUMERS for why this is not a way of
        # quietly shrinking the number.
        if key in DYNAMIC_CONSUMERS:
            consumed.append((key, DYNAMIC_CONSUMERS[key] + " (dynamic)"))
            continue
        accessor = re.compile(r"\b" + re.escape(key) + r"\s*\(")
        literal = re.compile('"' + re.escape(key) + '"')
        real_hit = None
        list_hit = False
        for name, text in blobs.items():
            if key not in text:
                continue  # cheap reject before the two regexes
            if accessor.search(text) or literal.search(text):
                if name in LIST_ONLY:
                    list_hit = True
                else:
                    real_hit = name
                    break
        if real_hit:
            consumed.append((key, real_hit))
        elif list_hit:
            listed_only.append(key)
        else:
            never.append(key)
    return consumed, listed_only, never


# ---------------------------------------------------------------------------
# Baseline
# ---------------------------------------------------------------------------


def load_baseline():
    if not os.path.exists(BASELINE):
        return {}
    with open(BASELINE, encoding="utf-8") as fh:
        return json.load(fh)["unconsumed"]


def write_baseline(unconsumed, previous):
    """Keep the bucket tag of keys already baselined; tag new ones `UNCLASSIFIED`."""
    out = {k: previous.get(k, "UNCLASSIFIED") for k in sorted(unconsumed)}
    with open(BASELINE, "w", encoding="utf-8", newline="\n") as fh:
        json.dump(
            {
                "_comment": [
                    "Options that no slicing code reads, as found by tools/option_audit.py.",
                    "This is accepted, shrinking debt: every key here must also have a row",
                    "in docs/OPTIONS.md giving the reason. Regenerate with",
                    "`python tools/option_audit.py --write-baseline` and review the diff.",
                    "Buckets: " + ", ".join(BUCKETS),
                ],
                "unconsumed": out,
            },
            fh,
            indent=1,
        )
        fh.write("\n")
    return out


FIX_WIRE = """\
  Either wire it -- read it where it belongs and make it change the output --
  or, if it cannot affect this port's output, record it as accepted debt:

      python tools/option_audit.py --write-baseline

  then set its bucket in tools/option_audit_baseline.json to one of
  {buckets}
  and add a row to docs/OPTIONS.md with a one-line reason. A key with no reason
  is not accepted debt, it is an undocumented silent-ignore bug."""

FIX_SHRINK = """\
  Good news: these were accepted debt and something now reads them. Shrink the
  baseline so the debt stays honest:

      python tools/option_audit.py --write-baseline

  and delete their rows from docs/OPTIONS.md (or move them to the "Wired since
  the audit" section)."""


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--write-baseline", action="store_true")
    ap.add_argument("--json", metavar="PATH")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    keys = extract_keys()
    blobs = load_blobs()
    consumed, listed_only, never = classify(keys, blobs)
    unconsumed = set(listed_only) | set(never)

    print("options in table   :", len(keys))
    print("consumed somewhere :", len(consumed))
    print("invalidation-only  :", len(listed_only))
    print("never read at all  :", len(never))
    print("unconsumed total   :", len(unconsumed))

    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump(
                {"listed_only": sorted(listed_only), "never": sorted(never)},
                fh,
                indent=1,
            )

    if not args.quiet:
        print("\n-- invalidation-only (parsed, diffed, never consulted) --")
        for k in sorted(listed_only):
            print("  ", k)
        print("\n-- never referenced outside the config module --")
        for k in sorted(never):
            print("  ", k)

    previous = load_baseline()
    if args.write_baseline:
        out = write_baseline(unconsumed, previous)
        print("\nbaseline rewritten:", BASELINE, "(%d keys)" % len(out))
        missing = [k for k, v in out.items() if v == "UNCLASSIFIED"]
        if missing:
            print("  %d key(s) still UNCLASSIFIED:" % len(missing), ", ".join(missing))
        return 0

    added = sorted(unconsumed - set(previous))
    removed = sorted(set(previous) - unconsumed)

    doc = ""
    if os.path.exists(OPTIONS_DOC):
        with open(OPTIONS_DOC, encoding="utf-8") as fh:
            doc = fh.read()
    undocumented = sorted(k for k in previous if "`%s`" % k not in doc)
    unclassified = sorted(k for k, v in previous.items() if v not in BUCKETS)

    failed = False

    if added:
        failed = True
        print(
            "\nFAIL: %d config option(s) are defined but nothing in the slicer "
            "reads them,\n      and they are not in the accepted baseline:\n" % len(added)
        )
        for k in added:
            print("   ", k)
        print()
        print(FIX_WIRE.format(buckets=", ".join(BUCKETS)))

    if removed:
        failed = True
        print(
            "\nFAIL: %d baselined option(s) are now consumed by slicing code:\n"
            % len(removed)
        )
        for k in removed:
            print("   ", k)
        print()
        print(FIX_SHRINK)

    if unclassified:
        failed = True
        print(
            "\nFAIL: %d baselined option(s) have no bucket. Set each to one of %s.\n"
            % (len(unclassified), ", ".join(BUCKETS))
        )
        for k in unclassified:
            print("   ", k)

    if undocumented:
        failed = True
        print(
            "\nFAIL: %d baselined option(s) have no row in docs/OPTIONS.md.\n"
            "      Accepted debt needs a written reason; add `key` and one line.\n"
            % len(undocumented)
        )
        for k in undocumented:
            print("   ", k)

    if not failed:
        print(
            "\nOK: the unconsumed set matches the baseline "
            "(%d accepted, all documented)." % len(previous)
        )
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
