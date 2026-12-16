"""Measure a slice's G-code for evidence that a feature actually ran.

This is the measuring half of `run_reachability.py`. It parses an emitted
G-code file once into a small set of per-role, per-layer aggregates, and
exposes them through named metrics that the feature matrix references.

Nothing here knows what a feature *is*. It only answers questions of the form
"how many extruding moves were tagged `Outer wall`", "how many of them also
changed Z", "how many distinct `M106 S` values does the body carry". The
matrix turns those into signatures by pairing a metric with what it must read
when the feature is on and what it must read when the feature is off.

## What "body" means, and why it matters

The start and end G-code of a real machine profile is a small program in its
own right: the BBL preamble alone sets `M106`, `M104`, `M204` and homes the
machine. Every one of those would be a false positive for "the slicer emitted
a fan change" or "the slicer emitted an acceleration". So every metric below
counts only lines whose current extrusion role is a *slicer* role -- anything
inside a `;TYPE:Custom` block, or before the first role tag, is excluded. The
`raw_line_matches` metric is the deliberate exception, and the matrix says so
where it uses it.

## Role tags

Our exporter writes the non-BBL spelling (`;TYPE:Outer wall`); OrcaSlicer
writes `; FEATURE:Outer wall` on BBL machines. Both are accepted so a ground
truth file can be pushed through the same metrics for comparison.
"""

import math
import re

# `;TYPE:Outer wall` (ours) or `; FEATURE:Outer wall` (BBL ground truth).
ROLE_RE = re.compile(r"^;\s*(?:TYPE|FEATURE):\s*(.+?)\s*$")
LAYER_RE = re.compile(r"^;\s*(?:LAYER_CHANGE|CHANGE_LAYER)\s*$")
# `G1 X1 Y2 E.5 F3000`, `G0 Z.6 F30000`, `G2 X1 Y2 I3 J4 E.5`.
MOVE_RE = re.compile(r"^(G[0-3])(?=[\s;]|$)(.*)$")
WORD_RE = re.compile(r"([XYZEFIJ])\s*(-?[0-9.]+)")

EXCLUDED_ROLES = {"custom", "unknown"}


def _f(v):
    try:
        return float(v)
    except ValueError:
        return None


class Move:
    """One executed G0/G1/G2/G3, resolved into absolute machine state."""

    __slots__ = ("role", "layer", "x", "y", "z", "dx", "dy", "dz", "e", "f", "arc", "length")

    def __init__(self, role, layer, x, y, z, dx, dy, dz, e, f, arc, length):
        self.role = role
        self.layer = layer
        self.x, self.y, self.z = x, y, z
        self.dx, self.dy, self.dz = dx, dy, dz
        self.e = e
        self.f = f
        self.arc = arc
        self.length = length

    @property
    def extruding(self):
        return self.e > 0.0 and (self.dx != 0.0 or self.dy != 0.0)


class Parsed:
    """Everything `metric()` can be asked about one G-code file."""

    def __init__(self, path):
        self.path = str(path)
        self.moves = []
        self.lines = []
        self.body_lines = []
        self.roles = []  # role of each line, parallel to self.lines
        self.layer_z = []  # Z recorded at each `;LAYER_CHANGE`
        self.fan_body = []  # (layer, speed) for every body M106
        self.wipe_blocks = 0
        self.m900 = 0
        self._parse()

    # -- parsing ----------------------------------------------------------
    def _parse(self):
        role = "unknown"
        layer = 0
        x = y = z = 0.0
        f = 0.0
        rel_e = True  # M83; every profile in the matrix sets one explicitly
        last_e = 0.0  # only consulted under M82 (absolute E)
        with open(self.path, encoding="utf-8", errors="replace") as fh:
            raw = fh.read().splitlines()
        for line in raw:
            self.lines.append(line)
            s = line.strip()
            m = ROLE_RE.match(s)
            if m:
                role = m.group(1).strip().lower()
                self.roles.append(role)
                continue
            if LAYER_RE.match(s):
                layer += 1
                self.roles.append(role)
                continue
            self.roles.append(role)
            body = role not in EXCLUDED_ROLES
            if body:
                self.body_lines.append(s)
            if s.startswith(";Z:") or s.startswith("; Z_HEIGHT:"):
                v = _f(s.split(":", 1)[1].strip())
                if v is not None:
                    self.layer_z.append(v)
                continue
            # The BBL reserved-tag table spells it `; WIPE_START`, the generic one
            # `;WIPE_START` (GCodeProcessor::reserved_tag); the exporter picks the
            # table from `is_BBL_printer`, which the pipeline now sets.
            if s.startswith(";WIPE_START") or s.startswith("; WIPE_START"):
                self.wipe_blocks += 1
                continue
            if s.startswith(";"):
                continue
            code = s.split(";", 1)[0].strip()
            if not code:
                continue
            if code.startswith("M83"):
                rel_e = True
                continue
            if code.startswith("M82"):
                rel_e = False
                continue
            if code.startswith("G92"):
                gw = dict(WORD_RE.findall(code[3:]))
                if "E" in gw:
                    last_e = _f(gw["E"]) or 0.0
                continue
            if code.startswith("M106") and body:
                # `M106 P2 S100` addresses the auxiliary fan, not the part fan.
                if re.search(r"\bP[1-9]", code):
                    continue
                mm = re.search(r"S\s*(-?[0-9.]+)", code)
                self.fan_body.append((layer, float(mm.group(1)) if mm else 255.0))
                continue
            if code.startswith("M107") and body:
                self.fan_body.append((layer, 0.0))
                continue
            if code.startswith("M900"):
                self.m900 += 1
                continue
            mv = MOVE_RE.match(code)
            if not mv:
                continue
            g = mv.group(1)
            words = dict(WORD_RE.findall(mv.group(2)))
            nx = _f(words["X"]) if "X" in words else x
            ny = _f(words["Y"]) if "Y" in words else y
            nz = _f(words["Z"]) if "Z" in words else z
            if "F" in words:
                f = _f(words["F"]) or f
            e = 0.0
            if "E" in words:
                ev = _f(words["E"]) or 0.0
                if rel_e:
                    e = ev
                else:
                    e = ev - last_e
                    last_e = ev
            dx, dy, dz = nx - x, ny - y, nz - z
            if g in ("G2", "G3"):
                length = _arc_length(x, y, nx, ny, _f(words.get("I", "0")) or 0.0,
                                     _f(words.get("J", "0")) or 0.0)
                arc = True
            else:
                length = math.hypot(dx, dy)
                arc = False
            self.moves.append(Move(role, layer, nx, ny, nz, dx, dy, dz, e, f, arc, length))
            x, y, z = nx, ny, nz

    # -- helpers used by the metrics --------------------------------------
    def body_moves(self, role=None):
        out = []
        for m in self.moves:
            if m.role in EXCLUDED_ROLES:
                continue
            if role is not None and m.role != role.lower():
                continue
            out.append(m)
        return out

    def extruding(self, role=None):
        return [m for m in self.body_moves(role) if m.extruding]

    def loops(self, role):
        """Contiguous runs of extruding moves inside one role block.

        A "loop" here is one uninterrupted stretch of extrusion tagged with the
        given role: the walls of one island on one layer. Used by the seam
        metrics, which need each loop's start point.
        """
        runs, cur = [], []
        target = role.lower()
        for m in self.moves:
            if m.role != target:
                if cur:
                    runs.append(cur)
                    cur = []
                continue
            if m.extruding:
                cur.append(m)
            elif cur:
                runs.append(cur)
                cur = []
        if cur:
            runs.append(cur)
        return runs


def _arc_length(x0, y0, x1, y1, i, j):
    cx, cy = x0 + i, y0 + j
    r = math.hypot(x0 - cx, y0 - cy)
    a0 = math.atan2(y0 - cy, x0 - cx)
    a1 = math.atan2(y1 - cy, x1 - cx)
    da = abs(a1 - a0)
    if da > math.pi:
        da = 2 * math.pi - da
    return r * da


# ---------------------------------------------------------------------------
# Metrics
# ---------------------------------------------------------------------------
#
# Each takes the parsed file and the matrix entry's parameters and returns one
# float. Adding one here is how a new feature gets a signature; the matrix
# refers to it by name.


def _role_moves(p, role, **_):
    return float(len(p.extruding(role)))


def _role_path_mm(p, role, **_):
    return sum(m.length for m in p.extruding(role))


def _role_e_mm(p, role, **_):
    return sum(m.e for m in p.extruding(role))


def _role_feedrate_hits(p, role, mm_s, tol=0.6, **_):
    """Extruding moves in `role` commanded at `mm_s` mm/s (G-code F is mm/min)."""
    want = float(mm_s) * 60.0
    return float(sum(1 for m in p.extruding(role) if abs(m.f - want) <= float(tol) * 60.0))


def _role_distinct_feedrates(p, role, **_):
    return float(len({round(m.f, 3) for m in p.extruding(role)}))


def _role_max_feedrate(p, role, **_):
    v = [m.f for m in p.extruding(role)]
    return max(v) / 60.0 if v else 0.0


def _role_min_feedrate(p, role, **_):
    v = [m.f for m in p.extruding(role) if m.f > 0]
    return min(v) / 60.0 if v else 0.0


def _role_median_segment_mm(p, role, **_):
    v = sorted(m.length for m in p.extruding(role))
    return v[len(v) // 2] if v else 0.0


def _arc_moves(p, **_):
    return float(sum(1 for m in p.body_moves() if m.arc))


def _cube_wall_fuzz(p, stat="beyond", thickness=0.3, **_):
    """Statistics of how far a fuzzed cube's outer wall strays from the flat wall.

    Every extruding outer-wall point above the (unfuzzed) first layer is read as
    a signed perpendicular offset from the nearest of the four wall lines
    (positive = inwards), skipping points within 0.8 mm of a corner and points
    exactly on the model's own boundary (half the wall line width outside the
    wall), where the loop is split for overhang detection.

    `stat="beyond"`: the fraction of offsets larger than `thickness` in
    magnitude. The uniform `classic` noise is `random * 2 - 1` scaled by the
    thickness and never exceeds it; libnoise's Perlin, Billow and RidgedMulti
    sum octaves and do.
    `stat="repeats"`: the fraction of consecutive points with the same offset
    (within 1.5 um). Voronoi noise is constant over a cell, so neighbours share
    it; independent draws almost never do.
    """
    pts = [m for m in p.extruding("Outer wall") if m.layer > 1]
    if not pts:
        return 0.0
    xs = sorted(m.x for m in pts)
    ys = sorted(m.y for m in pts)
    cx0, cy0 = (xs[0] + xs[-1]) / 2, (ys[0] + ys[-1]) / 2
    qx, qy = (xs[-1] - xs[0]) / 4, (ys[-1] - ys[0]) / 4

    def mode(v):
        c = {}
        for x in v:
            k = round(x, 3)
            c[k] = c.get(k, 0) + 1
        return max(c, key=c.get) if c else None

    # The model's own boundary: where the fuzzed loop is split against the
    # lower layer for overhang detection, the split point lies exactly on it,
    # once per crossing, so it is by far the most frequent coordinate of each
    # wall's points. The flat wall is half a line width (0.21 mm) inside it.
    right = mode(m.x for m in pts if m.x > cx0 and abs(m.y - cy0) < qy)
    left = mode(m.x for m in pts if m.x < cx0 and abs(m.y - cy0) < qy)
    top = mode(m.y for m in pts if m.y > cy0 and abs(m.x - cx0) < qx)
    bottom = mode(m.y for m in pts if m.y < cy0 and abs(m.x - cx0) < qx)
    if None in (right, left, top, bottom):
        return 0.0
    edge = 0.21  # half the outer wall line width: the model boundary
    cx, cy = (right + left) / 2, (top + bottom) / 2
    hx, hy = (right - left) / 2 - edge, (top - bottom) / 2 - edge
    offsets = []
    for m in pts:
        lx, ly = m.x - cx, m.y - cy
        if abs(abs(lx) - (hx + edge)) < 0.0015 or abs(abs(ly) - (hy + edge)) < 0.0015:
            offsets.append(None)
            continue
        if abs(lx) < hx - 0.8 and abs(abs(ly) - hy) < 0.8:
            offsets.append(hy - abs(ly))
        elif abs(ly) < hy - 0.8 and abs(abs(lx) - hx) < 0.8:
            offsets.append(hx - abs(lx))
        else:
            offsets.append(None)
    vals = [o for o in offsets if o is not None]
    if not vals:
        return 0.0
    if stat == "beyond":
        return sum(1 for o in vals if abs(o) > thickness + 0.0005) / len(vals)
    if stat == "repeats":
        rep = sum(1 for a, b in zip(offsets, offsets[1:])
                  if a is not None and b is not None and abs(a - b) < 0.0015)
        return rep / len(vals)
    raise KeyError("cube_wall_fuzz: unknown stat %r" % stat)


def _extruding_arc_moves(p, role=None, **_):
    """`G2`/`G3` moves that extrude: what arc fitting emits, and nothing else.

    `arc_moves` also counts the non-extruding `G17` / `G3 Z.. I.. J.. P1` spiral
    lift the exporter writes on every layer change under `z_hop_types = Auto
    Lift` (GCode.cpp:5211-5212 forces `LiftType::SpiralLift` there, emitted by
    `GCodeWriter::_spiral_travel_to_z`, GCodeWriter.cpp:695-713). That travel is
    upstream behaviour, independent of `enable_arc_fitting`, and it inherits
    whatever `;TYPE:` the layer's last extrusion set.
    """
    return float(sum(1 for m in p.extruding(role) if m.arc))


def _z_ramp_extruding_moves(p, role=None, eps=1e-4, **_):
    """Extruding moves that also change Z: the fingerprint of a ramping loop.

    Spiral vase makes every wall move one of these; a scarf joint makes the
    first and last few moves of a loop into them. A flat layer has none, which
    is what makes it a usable signature.
    """
    return float(sum(1 for m in p.extruding(role) if abs(m.dz) > float(eps)))


def _distinct_fan_speeds(p, **_):
    return float(len({round(s, 1) for _, s in p.fan_body}))


def _fan_commands(p, **_):
    return float(len(p.fan_body))


def _max_fan_speed(p, **_):
    return max((s for _, s in p.fan_body), default=0.0)


def _fan_speed_hits(p, percent, tol=1.0, **_):
    """Body `M106` commands that set the fan to `percent` of full.

    `M106 S` is the 0-255 scale, so a configured 20% lands at 51. Counting hits
    at one configured value is the only fan signature that survives the
    overhang and bridge fan overrides, which drive the fan to 255 on some
    layers whatever the base speed is.
    """
    want = float(percent) / 100.0 * 255.0
    return float(sum(1 for _, s in p.fan_body if abs(s - want) <= float(tol)))


def _retract_moves(p, **_):
    return float(sum(1 for m in p.body_moves() if m.e < 0))


def _max_retract_mm(p, **_):
    return max((-m.e for m in p.body_moves() if m.e < 0), default=0.0)


def _wipe_blocks(p, **_):
    return float(p.wipe_blocks)


def _m900_lines(p, **_):
    return float(p.m900)


def _layers(p, **_):
    return float(len(p.layer_z))


def _distinct_layer_z(p, **_):
    return float(len({round(z, 4) for z in p.layer_z}))


def _role_layers(p, role, **_):
    """How many distinct layer indices carry any extrusion of this role."""
    return float(len({m.layer for m in p.extruding(role)}))


def _support_only_layers(p, **_):
    """Layer indices with support extrusion and no object extrusion.

    Classic support synchronises its own Z ladder and produces these; the
    organic/tree generator synchronises with the object and produces none.
    """
    obj_roles = {"outer wall", "inner wall", "sparse infill", "internal solid infill",
                 "top surface", "bottom surface", "bridge", "internal bridge",
                 "overhang wall", "gap infill", "ironing"}
    sup, obj = set(), set()
    for m in p.extruding():
        if m.role.startswith("support"):
            sup.add(m.layer)
        elif m.role in obj_roles:
            obj.add(m.layer)
    return float(len(sup - obj))


def _seam_rear_fraction(p, role="outer wall", frac=0.1, **_):
    """Fraction of loops whose start point sits in the rear (max-Y) band.

    `seam_position = rear` should drive this to ~1; any other mode leaves it
    near the value a blind placement would give.
    """
    runs = p.loops(role)
    if not runs:
        return 0.0
    hits = 0
    for run in runs:
        ys = [m.y for m in run]
        lo, hi = min(ys), max(ys)
        if hi - lo < 1e-6:
            continue
        # The start point is where the first extruding move began.
        start_y = run[0].y - run[0].dy
        if start_y >= hi - float(frac) * (hi - lo):
            hits += 1
    return hits / len(runs)


def _role_direction_share(p, role, angle_deg, tol_deg=6.0, min_len=0.6, **_):
    """Share of a role's extruded length running at a given heading (mod 180°).

    Infill generators are separated by the line directions they emit, not only
    by how much they emit: the rectilinear family lays 0/45/90/135° on this
    bed, while `FillAdaptive`'s octree lays the projected cube diagonals at
    60/120°. That makes a direction band a *specific* fingerprint of one
    generator rather than a generic "the number moved" check.
    """
    want, tol = float(angle_deg) % 180.0, float(tol_deg)
    tot = hit = 0.0
    for m in p.extruding(role):
        if m.length < float(min_len) or m.arc:
            continue
        tot += m.length
        a = math.degrees(math.atan2(m.dy, m.dx)) % 180.0
        d = abs(a - want)
        d = min(d, 180.0 - d)
        if d <= tol:
            hit += m.length
    return hit / tot if tot > 0 else 0.0


def _role_top_layer_share(p, role, top_frac=0.3, **_):
    """Share of a role's extruded length laid in the topmost slice of layers.

    Lightning infill exists only to hold up solid surfaces, so it bunches under
    the top shells and all but disappears deeper in the part. A space-filling
    pattern spreads evenly and lands near `top_frac`.
    """
    by_layer = {}
    for m in p.extruding(role):
        by_layer[m.layer] = by_layer.get(m.layer, 0.0) + m.length
    if not by_layer:
        return 0.0
    hi = max(m.layer for m in p.extruding())
    lo = hi * (1.0 - float(top_frac))
    tot = sum(by_layer.values())
    top = sum(v for k, v in by_layer.items() if k >= lo)
    return top / tot if tot > 0 else 0.0


def _body_line_matches(p, pattern, **_):
    rx = re.compile(pattern)
    return float(sum(1 for ln in p.body_lines if rx.search(ln)))


def _body_bare_feedrates(p, multiple_of=None, **_):
    """Bare `G1 F<v>` lines: a feedrate command that moves nothing.

    With `multiple_of`, only the ones whose value is an exact multiple of it.
    `multiple_of: 60` is the fingerprint of `GCode/PressureEqualizer`, which
    computes a new feedrate in whole mm/s and lets the writer multiply by 60,
    where the exporter's own role speeds come out fractional (`G1 F9711.569`).
    That distinction survives `CoolingBuffer`'s elimination of redundant `F`
    words, which a plain count of these lines does not.
    """
    rx = re.compile(r"^G1 F([0-9]+(?:\.[0-9]+)?)$")
    n = 0
    for ln in p.body_lines:
        m = rx.match(ln.strip())
        if m is None:
            continue
        if multiple_of is None:
            n += 1
        else:
            k = float(m.group(1)) / float(multiple_of)
            if abs(k - round(k)) < 1e-9:
                n += 1
    return float(n)


def _raw_line_matches(p, pattern, **_):
    """Whole file, custom G-code included. Use only where the preamble is the
    point; everything else should use `body_line_matches`."""
    rx = re.compile(pattern)
    return float(sum(1 for ln in p.lines if rx.search(ln)))


def _extruding_moves(p, **_):
    return float(len(p.extruding()))


def _path_mm(p, **_):
    return sum(m.length for m in p.extruding())


METRICS = {
    "role_moves": _role_moves,
    "role_path_mm": _role_path_mm,
    "role_e_mm": _role_e_mm,
    "role_feedrate_hits": _role_feedrate_hits,
    "role_distinct_feedrates": _role_distinct_feedrates,
    "role_max_feedrate": _role_max_feedrate,
    "role_min_feedrate": _role_min_feedrate,
    "role_median_segment_mm": _role_median_segment_mm,
    "role_layers": _role_layers,
    "role_direction_share": _role_direction_share,
    "role_top_layer_share": _role_top_layer_share,
    "arc_moves": _arc_moves,
    "extruding_arc_moves": _extruding_arc_moves,
    "cube_wall_fuzz": _cube_wall_fuzz,
    "z_ramp_extruding_moves": _z_ramp_extruding_moves,
    "distinct_fan_speeds": _distinct_fan_speeds,
    "fan_commands": _fan_commands,
    "max_fan_speed": _max_fan_speed,
    "fan_speed_hits": _fan_speed_hits,
    "retract_moves": _retract_moves,
    "max_retract_mm": _max_retract_mm,
    "wipe_blocks": _wipe_blocks,
    "m900_lines": _m900_lines,
    "layers": _layers,
    "distinct_layer_z": _distinct_layer_z,
    "support_only_layers": _support_only_layers,
    "seam_rear_fraction": _seam_rear_fraction,
    "body_line_matches": _body_line_matches,
    "body_bare_feedrates": _body_bare_feedrates,
    "raw_line_matches": _raw_line_matches,
    "extruding_moves": _extruding_moves,
    "path_mm": _path_mm,
}


def metric(parsed, spec):
    """Evaluate one matrix `signature.metric` spec against a parsed file."""
    params = dict(spec)
    name = params.pop("name")
    fn = METRICS.get(name)
    if fn is None:
        raise KeyError("unknown metric %r; known: %s" % (name, ", ".join(sorted(METRICS))))
    return float(fn(parsed, **params))


def describe(spec):
    params = ", ".join("%s=%s" % (k, v) for k, v in spec.items() if k != "name")
    return "%s(%s)" % (spec["name"], params)
