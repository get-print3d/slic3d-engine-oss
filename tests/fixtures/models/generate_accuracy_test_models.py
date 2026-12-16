#!/usr/bin/env python3
"""Generate STL test models for Stage 0 accuracy validation against Orca Slicer.

Models are written in binary STL format using only stdlib (no numpy).
Each model exercises different slicing features to validate slicer accuracy.

Usage:
    python generate_accuracy_test_models.py [--output-dir DIR]
"""

import argparse
import math
import os
import struct
import sys
from typing import List, Tuple

Vec3 = Tuple[float, float, float]
Triangle = Tuple[Vec3, Vec3, Vec3]  # 3 vertices


def cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def normalize(v: Vec3) -> Vec3:
    length = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
    if length < 1e-12:
        return (0.0, 0.0, 0.0)
    return (v[0] / length, v[1] / length, v[2] / length)


def facet_normal(t: Triangle) -> Vec3:
    edge1 = sub(t[1], t[0])
    edge2 = sub(t[2], t[0])
    return normalize(cross(edge1, edge2))


def write_binary_stl(path: str, triangles: List[Triangle]) -> None:
    with open(path, "wb") as f:
        header = b"\x00" * 80
        f.write(header)
        f.write(struct.pack("<I", len(triangles)))
        for tri in triangles:
            n = facet_normal(tri)
            f.write(struct.pack("<3f", *n))
            for vertex in tri:
                f.write(struct.pack("<3f", *vertex))
            f.write(struct.pack("<H", 0))  # attribute byte count


def make_box(x0: float, y0: float, z0: float, x1: float, y1: float, z1: float) -> List[Triangle]:
    """Axis-aligned box from (x0,y0,z0) to (x1,y1,z1)."""
    v = [
        (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),  # bottom
        (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),  # top
    ]
    faces = [
        # bottom (z0) - normal -Z
        (v[0], v[2], v[1]), (v[0], v[3], v[2]),
        # top (z1) - normal +Z
        (v[4], v[5], v[6]), (v[4], v[6], v[7]),
        # front (y0)
        (v[0], v[1], v[5]), (v[0], v[5], v[4]),
        # back (y1)
        (v[2], v[3], v[7]), (v[2], v[7], v[6]),
        # left (x0)
        (v[0], v[4], v[7]), (v[0], v[7], v[3]),
        # right (x1)
        (v[1], v[2], v[6]), (v[1], v[6], v[5]),
    ]
    return faces


def make_cylinder(cx: float, cy: float, z0: float, z1: float, radius: float, segments: int = 32) -> List[Triangle]:
    """Vertical cylinder centered at (cx, cy) from z0 to z1."""
    tris: List[Triangle] = []
    top_center = (cx, cy, z1)
    bot_center = (cx, cy, z0)

    for i in range(segments):
        angle0 = 2.0 * math.pi * i / segments
        angle1 = 2.0 * math.pi * ((i + 1) % segments) / segments

        bx0 = cx + radius * math.cos(angle0)
        by0 = cy + radius * math.sin(angle0)
        bx1 = cx + radius * math.cos(angle1)
        by1 = cy + radius * math.sin(angle1)

        b0 = (bx0, by0, z0)
        b1 = (bx1, by1, z0)
        t0 = (bx0, by0, z1)
        t1 = (bx1, by1, z1)

        # side faces
        tris.append((b0, t0, t1))
        tris.append((b0, t1, b1))

        # top cap
        tris.append((top_center, t0, t1))

        # bottom cap
        tris.append((bot_center, b1, b0))

    return tris


def make_dome(cx: float, cy: float, z0: float, radius: float, segments: int = 32, rings: int = 16) -> List[Triangle]:
    """Upper hemisphere with a flat circular base at z=z0 (closed solid).

    The equator sits at z0 and the pole at z0+radius. Intended as a dome that
    prints flat-side-down on the build plate and exercises curved perimeters
    (ideal for G2/G3 arc-fitting tests and non-0.4 nozzle diameter sensitivity).
    """
    tris: List[Triangle] = []

    # Flat base disc at z=z0 (normal pointing -Z, i.e. fan triangles wound CW
    # when viewed from +Z / CCW when viewed from -Z).
    base_center = (cx, cy, z0)
    for j in range(segments):
        a0 = 2.0 * math.pi * j / segments
        a1 = 2.0 * math.pi * ((j + 1) % segments) / segments
        v0 = (cx + radius * math.cos(a0), cy + radius * math.sin(a0), z0)
        v1 = (cx + radius * math.cos(a1), cy + radius * math.sin(a1), z0)
        tris.append((base_center, v1, v0))

    # Hemisphere surface (ring = latitude band; rings+1 latitudes including pole).
    pole = (cx, cy, z0 + radius)
    for i in range(rings):
        phi0 = (math.pi / 2.0) * i / rings
        phi1 = (math.pi / 2.0) * (i + 1) / rings
        r0 = radius * math.cos(phi0)
        r1 = radius * math.cos(phi1)
        z0r = z0 + radius * math.sin(phi0)
        z1r = z0 + radius * math.sin(phi1)

        for j in range(segments):
            a0 = 2.0 * math.pi * j / segments
            a1 = 2.0 * math.pi * ((j + 1) % segments) / segments

            v00 = (cx + r0 * math.cos(a0), cy + r0 * math.sin(a0), z0r)
            v01 = (cx + r0 * math.cos(a1), cy + r0 * math.sin(a1), z0r)

            if i == rings - 1:
                # Top band: triangle fan to the pole.
                tris.append((v00, v01, pole))
            else:
                v10 = (cx + r1 * math.cos(a0), cy + r1 * math.sin(a0), z1r)
                v11 = (cx + r1 * math.cos(a1), cy + r1 * math.sin(a1), z1r)
                tris.append((v00, v01, v11))
                tris.append((v00, v11, v10))

    return tris


def make_offset_cylinder_ring(
    outer_cx: float,
    outer_cy: float,
    outer_r: float,
    inner_cx: float,
    inner_cy: float,
    inner_r: float,
    z0: float,
    z1: float,
    segments: int = 64,
) -> List[Triangle]:
    """A cylindrical ring whose inner bore is offset from the outer axis.

    Produces a solid tube whose wall thickness varies smoothly around the
    circumference (thinnest where the inner axis is shifted towards, thickest
    on the opposite side). Intended to exercise arachne's variable-width
    extrusion on walls that don't fit an integer number of 0.4mm perimeters.
    """
    tris: List[Triangle] = []

    # Outer wall (CCW from outside → +radial normals).
    for i in range(segments):
        a0 = 2.0 * math.pi * i / segments
        a1 = 2.0 * math.pi * ((i + 1) % segments) / segments

        b0 = (outer_cx + outer_r * math.cos(a0), outer_cy + outer_r * math.sin(a0), z0)
        b1 = (outer_cx + outer_r * math.cos(a1), outer_cy + outer_r * math.sin(a1), z0)
        t0 = (outer_cx + outer_r * math.cos(a0), outer_cy + outer_r * math.sin(a0), z1)
        t1 = (outer_cx + outer_r * math.cos(a1), outer_cy + outer_r * math.sin(a1), z1)

        tris.append((b0, t0, t1))
        tris.append((b0, t1, b1))

    # Inner wall (reversed winding → normals face the inner bore axis).
    for i in range(segments):
        a0 = 2.0 * math.pi * i / segments
        a1 = 2.0 * math.pi * ((i + 1) % segments) / segments

        ib0 = (inner_cx + inner_r * math.cos(a0), inner_cy + inner_r * math.sin(a0), z0)
        ib1 = (inner_cx + inner_r * math.cos(a1), inner_cy + inner_r * math.sin(a1), z0)
        it0 = (inner_cx + inner_r * math.cos(a0), inner_cy + inner_r * math.sin(a0), z1)
        it1 = (inner_cx + inner_r * math.cos(a1), inner_cy + inner_r * math.sin(a1), z1)

        tris.append((ib0, it1, it0))
        tris.append((ib0, ib1, it1))

    # Bottom annulus (normal -Z).
    for i in range(segments):
        a0 = 2.0 * math.pi * i / segments
        a1 = 2.0 * math.pi * ((i + 1) % segments) / segments

        ob0 = (outer_cx + outer_r * math.cos(a0), outer_cy + outer_r * math.sin(a0), z0)
        ob1 = (outer_cx + outer_r * math.cos(a1), outer_cy + outer_r * math.sin(a1), z0)
        ib0 = (inner_cx + inner_r * math.cos(a0), inner_cy + inner_r * math.sin(a0), z0)
        ib1 = (inner_cx + inner_r * math.cos(a1), inner_cy + inner_r * math.sin(a1), z0)

        tris.append((ob0, ib0, ib1))
        tris.append((ob0, ib1, ob1))

    # Top annulus (normal +Z).
    for i in range(segments):
        a0 = 2.0 * math.pi * i / segments
        a1 = 2.0 * math.pi * ((i + 1) % segments) / segments

        ot0 = (outer_cx + outer_r * math.cos(a0), outer_cy + outer_r * math.sin(a0), z1)
        ot1 = (outer_cx + outer_r * math.cos(a1), outer_cy + outer_r * math.sin(a1), z1)
        it0 = (inner_cx + inner_r * math.cos(a0), inner_cy + inner_r * math.sin(a0), z1)
        it1 = (inner_cx + inner_r * math.cos(a1), inner_cy + inner_r * math.sin(a1), z1)

        tris.append((ot0, ot1, it1))
        tris.append((ot0, it1, it0))

    return tris


# ─────────────────── Model 1: 20mm Calibration Cube ───────────────────
def generate_m1_calibration_cube() -> List[Triangle]:
    """Standard 20mm calibration cube. Simplest possible geometry."""
    return make_box(0, 0, 0, 20, 20, 20)


# ─────────────────── Model 2: Overhang Test (45° + 60° shelves) ───────
def generate_m2_overhang_test() -> List[Triangle]:
    """Vertical column with two horizontal shelves at different overhang angles.

    - Base column: 20x20x40mm
    - 45-degree shelf at z=20mm extending 15mm
    - 60-degree shelf at z=30mm extending 20mm

    This tests support generation and overhang handling.
    """
    tris: List[Triangle] = []

    # Main column
    tris.extend(make_box(0, 0, 0, 20, 20, 40))

    # 45-degree shelf at z=20, extending left (-X direction) 15mm, 5mm thick
    # The underside slopes at 45 degrees
    shelf1_top = 25.0
    shelf1_bot_inner = 20.0
    shelf1_bot_outer = 20.0  # flat bottom for simplicity, overhang is the horizontal extension
    shelf1_extend = 15.0

    # Simple box shelf (the overhang is the unsupported horizontal extension)
    tris.extend(make_box(-shelf1_extend, 2, shelf1_bot_outer, 0, 18, shelf1_top))

    # 60-degree shelf at z=30, extending right (+X direction) 20mm, 5mm thick
    shelf2_top = 35.0
    shelf2_bot = 30.0
    shelf2_extend = 20.0

    tris.extend(make_box(20, 2, shelf2_bot, 20 + shelf2_extend, 18, shelf2_top))

    return tris


# ─────────────────── Model 3: Bridge Test (two pillars + span) ────────
def generate_m3_bridge_test() -> List[Triangle]:
    """Two 10x10mm pillars 30mm apart with a 5mm-thick bridge spanning them at z=25.

    Tests bridging behavior and unsupported spans.
    """
    tris: List[Triangle] = []

    # Left pillar
    tris.extend(make_box(0, 0, 0, 10, 10, 30))

    # Right pillar
    tris.extend(make_box(40, 0, 0, 50, 10, 30))

    # Bridge span connecting them at z=25-30
    tris.extend(make_box(0, 0, 25, 50, 10, 30))

    return tris


# ─────────────────── Model 4: Thin-Wall Cylinder (vase-like) ──────────
def generate_m4_thin_wall_cylinder() -> List[Triangle]:
    """Hollow cylinder (like a vase). 30mm outer diameter, 1.2mm wall, 40mm tall.

    Tests thin-wall detection and perimeter-only regions.
    The wall thickness of 1.2mm = 3 perimeters at 0.4mm nozzle = exactly fills.
    """
    tris: List[Triangle] = []
    outer_r = 15.0
    inner_r = 15.0 - 1.2
    height = 40.0
    segments = 48
    cx, cy = 15.0, 15.0

    # Outer wall
    tris.extend(make_cylinder(cx, cy, 0, height, outer_r, segments))

    # Inner wall (reversed winding for inward-facing normals)
    inner = make_cylinder(cx, cy, 0, height, inner_r, segments)
    # Reverse triangle winding
    tris.extend([(t[0], t[2], t[1]) for t in inner])

    # Bottom ring (annular face at z=0)
    for i in range(segments):
        a0 = 2.0 * math.pi * i / segments
        a1 = 2.0 * math.pi * ((i + 1) % segments) / segments

        ox0 = cx + outer_r * math.cos(a0)
        oy0 = cy + outer_r * math.sin(a0)
        ox1 = cx + outer_r * math.cos(a1)
        oy1 = cy + outer_r * math.sin(a1)
        ix0 = cx + inner_r * math.cos(a0)
        iy0 = cy + inner_r * math.sin(a0)
        ix1 = cx + inner_r * math.cos(a1)
        iy1 = cy + inner_r * math.sin(a1)

        # Bottom ring triangles (normal pointing -Z)
        tris.append(((ox0, oy0, 0), (ix0, iy0, 0), (ix1, iy1, 0)))
        tris.append(((ox0, oy0, 0), (ix1, iy1, 0), (ox1, oy1, 0)))

    return tris


# ─────────── Models 11 & 12: Twin Pillar Cap (non-touching overhang) ─────
def _twin_pillar_cap(pillar_spacing: float) -> List[Triangle]:
    """Two separated cylindrical pillars with a flat rectangular cap on top.

    Shared geometry generator for M11 (30mm gap) and M12 (50mm gap).

    Parameters (pillar_spacing = distance between pillar centers):
    - Pillar 1: 5mm dia, 20mm tall, centered at (5, 5)
    - Pillar 2: 5mm dia, 20mm tall, centered at (5 + pillar_spacing, 5)
    - Cap: spans both pillars in X with 2.5mm overhang on each outer side,
      10mm in Y, 2mm thick, bottom at z=20

    At z=20 (cap-bottom layer), the slice contains three disjoint polygons:
    two pillar discs + one cap rectangle. The cap centroid sits between
    the pillars, outside both pillar disc X ranges, so the centroid-based
    overhang classifier unambiguously marks the cap as External Bridge.
    """
    tris: List[Triangle] = []
    pillar_radius = 2.5
    pillar_height = 20.0
    cap_thickness = 2.0

    p1_cx = 5.0
    p2_cx = 5.0 + pillar_spacing
    cy = 5.0
    segments = 10  # 4 tris/segment * 10 = 40 tris/pillar -> 80 tris total + 12 cap = 92

    tris.extend(make_cylinder(p1_cx, cy, 0.0, pillar_height, pillar_radius, segments))
    tris.extend(make_cylinder(p2_cx, cy, 0.0, pillar_height, pillar_radius, segments))

    cap_x0 = p1_cx - pillar_radius - 2.5
    cap_x1 = p2_cx + pillar_radius + 2.5
    cap_y0 = 0.0
    cap_y1 = 10.0
    cap_z0 = pillar_height
    cap_z1 = pillar_height + cap_thickness
    tris.extend(make_box(cap_x0, cap_y0, cap_z0, cap_x1, cap_y1, cap_z1))

    return tris


def generate_m11_twin_pillar_cap() -> List[Triangle]:
    """M11: pillar centers 30mm apart -> ~25mm unsupported bridge span."""
    return _twin_pillar_cap(pillar_spacing=30.0)


def generate_m12_twin_pillar_cap_wide() -> List[Triangle]:
    """M12: twin pillar cap with pillar centers 50mm apart (~45mm span).

    Paired with M11 to validate that External Bridge filament scales
    linearly with the unsupported bridge span.
    """
    return _twin_pillar_cap(pillar_spacing=50.0)


# ─────────────────── Model 5: Multi-Feature Part ─────────────────────
def generate_m5_multi_feature() -> List[Triangle]:
    """Complex part with multiple features:

    - Base plate: 60x40x5mm
    - Raised boss with hole location: 15mm cylinder, 20mm tall
    - Stepped feature (two stacked boxes of different sizes)
    - Thin rib (1mm x 20mm x 15mm)

    Tests mixed geometry, varying wall thickness, and realistic complexity.
    """
    tris: List[Triangle] = []

    # Base plate
    tris.extend(make_box(0, 0, 0, 60, 40, 5))

    # Cylindrical boss on top of base
    tris.extend(make_cylinder(15, 20, 5, 25, 7.5, 32))

    # Stepped feature: larger bottom box + smaller top box
    tris.extend(make_box(35, 5, 5, 55, 35, 15))   # lower step
    tris.extend(make_box(38, 10, 15, 52, 30, 25))  # upper step

    # Thin rib connecting boss area to step area
    tris.extend(make_box(22, 18, 5, 35, 19, 20))

    return tris


# ─────────────────── QUO-145: Expanded coverage fixtures ───────────────
# Each of these targets gcode-affecting settings that M1-M5 never exercise
# (skirt, brim, arachne, fuzzy_skin, spiral_mode, surface patterns, arc
# fitting, non-0.4mm nozzle). See QUO-145 for the full rationale.


# ─────────────────── Model 6: Tall thin pillar (skirt + brim) ─────────
def generate_m6_tall_pillar() -> List[Triangle]:
    """Tall thin pillar 10x10x60mm. The small first-layer footprint (100mm²)
    is well below the auto_brim threshold in default BBL profiles, so brim
    variants actually emit a brim. The tall thin aspect ratio also benefits
    from a skirt as a priming/adhesion check.
    """
    return make_box(0, 0, 0, 10, 10, 60)


# ─────────────────── Model 7: Offset ring (arachne + fuzzy_skin) ──────
def generate_m7_offset_ring() -> List[Triangle]:
    """Cylindrical ring with the inner bore offset from the outer axis.

    Outer R=10mm centered at origin, inner R=7mm offset +2mm in X, height
    25mm. Wall thickness varies smoothly from ~1mm (+X side) to ~5mm (-X
    side). The 1-to-5mm sweep spans widths where 0.4mm-nozzle classic walls
    drop into gap fill while arachne can use variable-width extrusions
    across the full wall — a clear ground-truth divergence between
    wall_generator=classic and wall_generator=arachne. The outer surface is
    curved (ideal for fuzzy_skin on external perimeters).
    """
    return make_offset_cylinder_ring(
        outer_cx=0.0, outer_cy=0.0, outer_r=10.0,
        inner_cx=2.0, inner_cy=0.0, inner_r=7.0,
        z0=0.0, z1=25.0,
        segments=64,
    )


# ─────────────────── Model 8: Solid cylinder (vase / spiral mode) ─────
def generate_m8_solid_vase_cylinder() -> List[Triangle]:
    """Solid cylinder R=15mm, height=40mm.

    With spiral_mode=0 it slices as a plain solid cylinder. With
    spiral_mode=1 Orca converts the model into a single-perimeter hollow
    vase (effectively a 1mm-wall open-top vase with a solid base). This
    differs from M4 (which is already a hollow STL with 1.2mm wall) — M8's
    geometry is solid so the spiral-mode conversion is unambiguous.
    """
    return make_cylinder(0, 0, 0, 40, 15, 48)


# ─────────────────── Model 9: Flat slab (surface patterns) ────────────
def generate_m9_flat_slab() -> List[Triangle]:
    """Thin flat slab 40x40x3mm. With default 3 bottom + 5 top shell layers
    out of 15 total, more than half of the layers are solid surface fills,
    making top_surface_pattern / bottom_surface_pattern choice (monotonic,
    monotonicline, concentric, hilbertcurve, …) plainly visible in the
    gcode extrusion paths.
    """
    return make_box(0, 0, 0, 40, 40, 3)


# ─────────────────── Model 10: Dome (arc fitting + nozzle size) ───────
def generate_m10_dome() -> List[Triangle]:
    """Dome — upper hemisphere with flat circular base, R=12mm (24mm
    diameter, 12mm tall).

    Every layer is a circle, so classic gcode output is dominated by short
    G1 polyline segments approximating the curve. With enable_arc_fitting=1
    and a tight resolution the same paths collapse into G2/G3 arc commands —
    a very visible difference. The circular geometry is also sensitive to
    nozzle diameter (line width, layer segmentation) so the 0.6mm nozzle
    variant shows clear layer-count and filament-usage shifts.
    """
    return make_dome(0, 0, 0, radius=12.0, segments=48, rings=24)


MODELS = {
    "M1_calibration_cube_20mm.stl": generate_m1_calibration_cube,
    "M2_overhang_shelves.stl": generate_m2_overhang_test,
    "M3_bridge_pillars.stl": generate_m3_bridge_test,
    "M4_thin_wall_cylinder.stl": generate_m4_thin_wall_cylinder,
    "M5_multi_feature_part.stl": generate_m5_multi_feature,
    "M6_tall_pillar.stl": generate_m6_tall_pillar,
    "M7_offset_ring.stl": generate_m7_offset_ring,
    "M8_solid_vase_cylinder.stl": generate_m8_solid_vase_cylinder,
    "M9_flat_slab.stl": generate_m9_flat_slab,
    "M10_dome.stl": generate_m10_dome,
    "M11_twin_pillar_cap.stl": generate_m11_twin_pillar_cap,
    "M12_twin_pillar_cap_wide.stl": generate_m12_twin_pillar_cap_wide,
}


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate accuracy test STL models")
    parser.add_argument(
        "--output-dir",
        default=os.path.join(os.path.dirname(__file__), "..", "accuracy_validation"),
        help="Output directory for STL files",
    )
    args = parser.parse_args()

    os.makedirs(args.output_dir, exist_ok=True)

    for filename, generator in MODELS.items():
        path = os.path.join(args.output_dir, filename)
        triangles = generator()
        write_binary_stl(path, triangles)
        print(f"  Generated {filename}: {len(triangles)} triangles")

    print(f"\nAll models written to: {args.output_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
