#!/usr/bin/env python3

import argparse
import math
import pathlib
import zipfile
from dataclasses import dataclass
from typing import Iterable, List, Sequence, Tuple


Point = Tuple[float, float, float]
Triangle = Tuple[Point, Point, Point]


@dataclass(frozen=True)
class Box:
    origin: Point
    size: Point


def box_triangles(box: Box) -> List[Triangle]:
    x, y, z = box.origin
    dx, dy, dz = box.size
    vertices = [
        (x, y, z),
        (x + dx, y, z),
        (x + dx, y + dy, z),
        (x, y + dy, z),
        (x, y, z + dz),
        (x + dx, y, z + dz),
        (x + dx, y + dy, z + dz),
        (x, y + dy, z + dz),
    ]

    faces = [
        (0, 1, 2), (0, 2, 3),
        (4, 6, 5), (4, 7, 6),
        (0, 5, 1), (0, 4, 5),
        (1, 6, 2), (1, 5, 6),
        (2, 7, 3), (2, 6, 7),
        (3, 4, 0), (3, 7, 4),
    ]
    return [(vertices[a], vertices[b], vertices[c]) for a, b, c in faces]


def write_ascii_stl(path: pathlib.Path, triangles: Sequence[Triangle], solid_name: str) -> None:
    lines = [f"solid {solid_name}"]
    for triangle in triangles:
        normal = triangle_normal(*triangle)
        lines.append(
            f"  facet normal {normal[0]: .6e} {normal[1]: .6e} {normal[2]: .6e}"
        )
        lines.append("    outer loop")
        for vertex in triangle:
            lines.append(
                f"      vertex {vertex[0]: .6e} {vertex[1]: .6e} {vertex[2]: .6e}"
            )
        lines.append("    endloop")
        lines.append("  endfacet")
    lines.append(f"endsolid {solid_name}")
    path.write_text("\n".join(lines) + "\n")


def triangle_normal(a: Point, b: Point, c: Point) -> Point:
    ux, uy, uz = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    vx, vy, vz = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
    nx = uy * vz - uz * vy
    ny = uz * vx - ux * vz
    nz = ux * vy - uy * vx
    length = math.sqrt(nx * nx + ny * ny + nz * nz)
    if length == 0.0:
        return (0.0, 0.0, 0.0)
    return (nx / length, ny / length, nz / length)


def write_obj(path: pathlib.Path, objects: Sequence[Tuple[str, Sequence[Box]]]) -> None:
    lines: List[str] = ["# Generated Stage 0 complex OBJ fixture"]
    vertex_offset = 1
    for name, boxes in objects:
        lines.append(f"o {name}")
        lines.append(f"g {name}")
        lines.append(f"usemtl {name}")
        object_vertices: List[Point] = []
        object_faces: List[Tuple[int, int, int]] = []
        for box in boxes:
            x, y, z = box.origin
            dx, dy, dz = box.size
            start = len(object_vertices) + vertex_offset
            object_vertices.extend(
                [
                    (x, y, z),
                    (x + dx, y, z),
                    (x + dx, y + dy, z),
                    (x, y + dy, z),
                    (x, y, z + dz),
                    (x + dx, y, z + dz),
                    (x + dx, y + dy, z + dz),
                    (x, y + dy, z + dz),
                ]
            )
            object_faces.extend(
                [
                    (start + 0, start + 1, start + 2),
                    (start + 0, start + 2, start + 3),
                    (start + 4, start + 6, start + 5),
                    (start + 4, start + 7, start + 6),
                    (start + 0, start + 5, start + 1),
                    (start + 0, start + 4, start + 5),
                    (start + 1, start + 6, start + 2),
                    (start + 1, start + 5, start + 6),
                    (start + 2, start + 7, start + 3),
                    (start + 2, start + 6, start + 7),
                    (start + 3, start + 4, start + 0),
                    (start + 3, start + 7, start + 4),
                ]
            )
        for vertex in object_vertices:
            lines.append(f"v {vertex[0]:.6f} {vertex[1]:.6f} {vertex[2]:.6f}")
        for face in object_faces:
            lines.append(f"f {face[0]} {face[1]} {face[2]}")
        vertex_offset += len(object_vertices)
    path.write_text("\n".join(lines) + "\n")


def build_overhang_support_triangles() -> List[Triangle]:
    return flattened_triangles(
        [
            Box((0.0, 0.0, 0.0), (12.0, 20.0, 24.0)),
            Box((12.0, 2.0, 18.0), (34.0, 16.0, 6.0)),
        ]
    )


def build_bridge_span_triangles() -> List[Triangle]:
    return flattened_triangles(
        [
            Box((0.0, 0.0, 0.0), (12.0, 20.0, 24.0)),
            Box((36.0, 0.0, 0.0), (12.0, 20.0, 24.0)),
            Box((0.0, 4.0, 24.0), (48.0, 12.0, 4.0)),
        ]
    )


def build_high_detail_objects() -> List[Tuple[str, Sequence[Box]]]:
    fins: List[Box] = [Box((0.0, 0.0, 0.0), (36.0, 36.0, 2.0))]
    for index in range(12):
        fins.append(Box((2.0 + index * 2.5, 4.0, 2.0), (0.8, 28.0, 14.0)))
    for index in range(8):
        fins.append(Box((4.0, 2.0 + index * 4.0, 2.0), (28.0, 0.6, 9.0)))
    return [("detail_fins", fins)]


def build_multi_volume_objects() -> List[Tuple[str, Sequence[Box]]]:
    return [
        ("left_body", [Box((0.0, 0.0, 0.0), (14.0, 14.0, 24.0))]),
        ("right_body", [Box((22.0, 0.0, 0.0), (14.0, 14.0, 24.0))]),
        ("top_cap", [Box((8.0, 16.0, 10.0), (20.0, 8.0, 10.0))]),
    ]


def build_metadata_model_xml() -> str:
    return """<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <metadata name="Title">Stage 0 Metadata Assembly</metadata>
  <metadata name="Designer">Codex Fixture Generator</metadata>
  <metadata name="Description">Two-body 3MF fixture with explicit metadata for Stage 0 corpus coverage.</metadata>
  <resources>
    <object id="1" type="model" name="metadata_left_plate">
      <mesh>
        <vertices>
          <vertex x="0" y="0" z="0"/>
          <vertex x="18" y="0" z="0"/>
          <vertex x="18" y="18" z="0"/>
          <vertex x="0" y="18" z="0"/>
          <vertex x="0" y="0" z="6"/>
          <vertex x="18" y="0" z="6"/>
          <vertex x="18" y="18" z="6"/>
          <vertex x="0" y="18" z="6"/>
        </vertices>
        <triangles>
          <triangle v1="0" v2="1" v3="2"/>
          <triangle v1="0" v2="2" v3="3"/>
          <triangle v1="4" v2="6" v3="5"/>
          <triangle v1="4" v2="7" v3="6"/>
          <triangle v1="0" v2="5" v3="1"/>
          <triangle v1="0" v2="4" v3="5"/>
          <triangle v1="1" v2="6" v3="2"/>
          <triangle v1="1" v2="5" v3="6"/>
          <triangle v1="2" v2="7" v3="3"/>
          <triangle v1="2" v2="6" v3="7"/>
          <triangle v1="3" v2="4" v3="0"/>
          <triangle v1="3" v2="7" v3="4"/>
        </triangles>
      </mesh>
    </object>
    <object id="2" type="model" name="metadata_right_tower">
      <mesh>
        <vertices>
          <vertex x="0" y="0" z="0"/>
          <vertex x="10" y="0" z="0"/>
          <vertex x="10" y="10" z="0"/>
          <vertex x="0" y="10" z="0"/>
          <vertex x="0" y="0" z="26"/>
          <vertex x="10" y="0" z="26"/>
          <vertex x="10" y="10" z="26"/>
          <vertex x="0" y="10" z="26"/>
        </vertices>
        <triangles>
          <triangle v1="0" v2="1" v3="2"/>
          <triangle v1="0" v2="2" v3="3"/>
          <triangle v1="4" v2="6" v3="5"/>
          <triangle v1="4" v2="7" v3="6"/>
          <triangle v1="0" v2="5" v3="1"/>
          <triangle v1="0" v2="4" v3="5"/>
          <triangle v1="1" v2="6" v3="2"/>
          <triangle v1="1" v2="5" v3="6"/>
          <triangle v1="2" v2="7" v3="3"/>
          <triangle v1="2" v2="6" v3="7"/>
          <triangle v1="3" v2="4" v3="0"/>
          <triangle v1="3" v2="7" v3="4"/>
        </triangles>
      </mesh>
    </object>
  </resources>
  <build>
    <item objectid="1"/>
    <item objectid="2" transform="1 0 0 0 1 0 0 0 1 24 4 0"/>
  </build>
</model>
"""


def flattened_triangles(boxes: Iterable[Box]) -> List[Triangle]:
    triangles: List[Triangle] = []
    for box in boxes:
        triangles.extend(box_triangles(box))
    return triangles


def write_3mf(path: pathlib.Path) -> None:
    content_types = """<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>
"""
    rels = """<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>
"""
    with zipfile.ZipFile(path, "w", compression=zipfile.ZIP_DEFLATED) as archive:
        archive.writestr("[Content_Types].xml", content_types)
        archive.writestr("_rels/.rels", rels)
        archive.writestr("3D/3dmodel.model", build_metadata_model_xml())


def generate_fixture(output_path: pathlib.Path) -> None:
    name = output_path.name
    output_path.parent.mkdir(parents=True, exist_ok=True)

    if name == "support_overhang_l.stl":
        write_ascii_stl(output_path, build_overhang_support_triangles(), "support_overhang_l")
        return
    if name == "bridge_span.stl":
        write_ascii_stl(output_path, build_bridge_span_triangles(), "bridge_span")
        return
    if name == "high_detail_fins.obj":
        write_obj(output_path, build_high_detail_objects())
        return
    if name == "multi_volume_columns.obj":
        write_obj(output_path, build_multi_volume_objects())
        return
    if name == "metadata_dual_plate.3mf":
        write_3mf(output_path)
        return
    raise SystemExit(f"Unsupported fixture output path: {output_path}")


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate Stage 0 complex geometry fixtures.")
    parser.add_argument("--output", required=True, help="Fixture path to generate.")
    args = parser.parse_args()

    output_path = pathlib.Path(args.output).resolve()
    generate_fixture(output_path)
    print(output_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
