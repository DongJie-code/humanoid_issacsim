#!/usr/bin/env python3
"""Turn selected upstream OBJ/STL meshes into visual-only, self-contained USD.

Source geometry remains under assets/external.  This conversion only changes
the container format; collision proxies and G1 control remain in Isaac Lab.
"""
from __future__ import annotations

import struct
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "assets" / "external"
OUTPUT = ROOT / "assets" / "scenario_props"


def obj_mesh(path):
    points, faces = [], []
    for line in path.read_text().splitlines():
        if line.startswith("v "):
            points.append(tuple(float(x) for x in line.split()[1:4]))
        elif line.startswith("f "):
            indices = [int(token.split("/")[0]) - 1 for token in line.split()[1:]]
            for index in range(1, len(indices) - 1):
                faces.append((indices[0], indices[index], indices[index + 1]))
    if not points or not faces:
        raise ValueError(f"Empty OBJ mesh: {path}")
    return points, faces


def stl_mesh(path, scale):
    data = path.read_bytes()
    if len(data) < 84:
        raise ValueError(f"Invalid STL: {path}")
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + count * 50:
        raise ValueError(f"Invalid binary STL face count: {path}")
    points = [tuple(v * scale for v in struct.unpack_from("<fff", data, 84 + i * 50 + 12 + j * 12))
              for i in range(count) for j in range(3)]
    return points, [(i * 3, i * 3 + 1, i * 3 + 2) for i in range(count)]


def write_usda(output, components):
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w") as file:
        file.write('#usda 1.0\n(\n    defaultPrim = "Asset"\n    upAxis = "Z"\n'
                   '    metersPerUnit = 1\n)\n'
                   'def Xform "Asset" {\n')
        for name, path, kind, scale, color, offset in components:
            points, faces = obj_mesh(path) if kind == "obj" else stl_mesh(path, scale)
            if kind == "stl_y_to_z":
                # Source tube is along +Y; the proven G1 pinch collider is
                # upright and centered on its origin.
                points = [(x - .014, z - .014, (y - .226) * (.35 / .452))
                          for x, y, z in points]
            points = [(x + offset[0], y + offset[1], z + offset[2]) for x, y, z in points]
            file.write(f'    def Mesh "{name}" {{\n')
            file.write('        point3f[] points = [')
            file.write(', '.join(f'({x:.7g}, {y:.7g}, {z:.7g})' for x, y, z in points))
            file.write(']\n        int[] faceVertexCounts = [')
            file.write(', '.join('3' for _ in faces))
            file.write(']\n        int[] faceVertexIndices = [')
            file.write(', '.join(str(i) for face in faces for i in face))
            file.write(f']\n        uniform token subdivisionScheme = "none"\n'
                       f'        color3f[] primvars:displayColor = [({color[0]}, {color[1]}, {color[2]})]\n'
                       '    }\n')
        file.write('}\n')
    print(f"Built {output.relative_to(ROOT)} ({output.stat().st_size:,} bytes)")


def build():
    hmg = SOURCE / "humanoidmimicgen"
    factory = SOURCE / "factory"
    jobs = {
        "powerdrill.usda": [
            ("Body", hmg / "powerdrill_b01/meshes/drill_body.obj", "obj", 1, (.95, .74, .11), (0, 0, -.175)),
            ("Battery", hmg / "powerdrill_b01/meshes/drill_battery.obj", "obj", 1, (.18, .20, .22), (0, 0, -.175)),
        ],
        "powerdrill_holder.usda": [
            ("Holder", hmg / "powerdrill_holder/meshes/powerdrill_holder.obj", "obj", 1, (.23, .26, .29), (0, 0, 0)),
        ],
        "lathe.usda": [
            ("Base", factory / "车床/meshes/base_link.STL", "stl", 1, (.24, .32, .39), (0, 0, 0)),
            ("Chuck", factory / "车床/meshes/crush.STL", "stl", 1, (.79, .80, .78), (0, 0, 0)),
        ],
        "factory_bin.usda": [
            ("Bin", factory / "料箱.STL", "stl", .001, (.22, .44, .65), (0, 0, 0)),
        ],
        "factory_bin_stand.usda": [
            ("Stand", factory / "料箱座.STL", "stl", .001, (.42, .45, .47), (0, 0, 0)),
        ],
        "aluminum_tube_mesh.usda": [
            ("Tube", factory / "铝管.STL", "stl", .001, (.72, .74, .76), (0, 0, 0)),
        ],
        "aluminum_tube_workpiece.usda": [
            ("Tube", factory / "铝管.STL", "stl_y_to_z", .001, (.72, .74, .76), (0, 0, 0)),
        ],
    }
    for name, components in jobs.items():
        if all(path.exists() for _, path, *_ in components):
            write_usda(OUTPUT / name, components)


if __name__ == "__main__":
    build()
