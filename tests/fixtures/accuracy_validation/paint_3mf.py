"""Add paint_supports="4" to the vertical facets of M2_overhang_shelves' lower
shelf outer end wall, in a real OrcaSlicer 2.3.2 --export-3mf project.

    python -I paint_3mf.py <in.3mf> <out.3mf>
"""
import re
import shutil
import sys
import zipfile

src, dst = sys.argv[1], sys.argv[2]
PART = "3D/Objects/M2_overhang_shelves.stl_1.model"

zin = zipfile.ZipFile(src)
part = zin.read(PART).decode("utf-8")

verts = [
    (float(m.group(1)), float(m.group(2)), float(m.group(3)))
    for m in re.finditer(r'<vertex x="([^"]+)" y="([^"]+)" z="([^"]+)"/>', part)
]
tris = [
    (int(m.group(1)), int(m.group(2)), int(m.group(3)), m.group(0))
    for m in re.finditer(r'<triangle v1="(\d+)" v2="(\d+)" v3="(\d+)"\s*/>', part)
]
print("vertices", len(verts), "triangles", len(tris))

# The lower shelf's outer end wall: x == -27.5 for all three vertices.
want = []
for i, (a, b, c, raw) in enumerate(tris):
    p = [verts[a], verts[b], verts[c]]
    # Vertical: the 2D projection is degenerate (a line).
    d = (p[1][0] - p[0][0]) * (p[2][1] - p[1][1]) - (p[1][1] - p[0][1]) * (p[2][0] - p[1][0])
    vertical = abs(d) < 1e-9
    on_wall = all(abs(q[0] - (-27.5)) < 1e-6 for q in p)
    if vertical and on_wall:
        want.append(i)
print("painting triangles", want)
assert want, "no vertical facet found on the lower shelf end wall"

out_part = part
for i in want:
    raw = tris[i][3]
    assert raw in out_part, raw
    painted = raw.replace("/>", ' paint_supports="4"/>')
    out_part = out_part.replace(raw, painted, 1)
assert out_part.count('paint_supports="4"') == len(want)

shutil.copy(src, dst)
# Rewrite the archive with the patched part.
zin2 = zipfile.ZipFile(src)
zout = zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED)
for info in zin2.infolist():
    data = zin2.read(info.filename)
    if info.filename == PART:
        data = out_part.encode("utf-8")
    zout.writestr(info, data)
zout.close()
print("wrote", dst)
