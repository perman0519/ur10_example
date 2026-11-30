"""Convert official UR10 visual meshes (.dae) to per-material .obj files for MuJoCo.

Usage:
    python3 -I tools/convert_ur_meshes.py models/assets/ur10

Reads   <root>/src/visual/*.dae and <root>/src/collision/*.stl
Writes  <root>/visual/<link>_<i>.obj, <root>/collision/<link>.stl
Prints  a JSON summary (per-part RGBA + bounding-box check vs the collision STL).
"""
import json
import shutil
import sys
from pathlib import Path

import numpy as np
import trimesh

LINKS = ["base", "shoulder", "upperarm", "forearm", "wrist1", "wrist2", "wrist3"]


def part_color(geom):
    vis = getattr(geom, "visual", None)
    mat = getattr(vis, "material", None)
    if mat is not None:
        for attr in ("main_color", "diffuse", "baseColorFactor"):
            c = getattr(mat, attr, None)
            if c is not None:
                c = np.asarray(c, dtype=float).ravel()[:4]
                if c.max() > 1.0:
                    c = c / 255.0
                if c.size == 3:
                    c = np.append(c, 1.0)
                return [round(float(x), 3) for x in c]
    return [0.7, 0.7, 0.7, 1.0]


def main(root):
    root = Path(root)
    src_v, src_c = root / "src" / "visual", root / "src" / "collision"
    out_v, out_c = root / "visual", root / "collision"
    out_v.mkdir(exist_ok=True)
    out_c.mkdir(exist_ok=True)

    summary = {}
    for link in LINKS:
        scene = trimesh.load(src_v / f"{link}.dae", force="scene")
        # dump(): every geometry instance with the scene-graph transform applied (meters).
        parts = scene.dump()
        # Merge parts that share the same color so we get few files.
        by_color = {}
        for g in parts:
            by_color.setdefault(tuple(part_color(g)), []).append(g)

        files = []
        all_v = []
        for i, (rgba, geoms) in enumerate(by_color.items()):
            m = trimesh.util.concatenate([trimesh.Trimesh(g.vertices, g.faces, process=False) for g in geoms])
            name = f"{link}_{i}"
            m.export(out_v / f"{name}.obj", file_type="obj", include_normals=True, include_texture=False)
            files.append({"name": name, "rgba": list(rgba), "faces": int(len(m.faces))})
            all_v.append(m.vertices)

        vb = np.vstack(all_v)
        stl = trimesh.load(src_c / f"{link}.stl")
        shutil.copy(src_c / f"{link}.stl", out_c / f"{link}.stl")
        summary[link] = {
            "parts": files,
            "visual_bbox": [vb.min(0).round(4).tolist(), vb.max(0).round(4).tolist()],
            "collision_bbox": [stl.bounds[0].round(4).tolist(), stl.bounds[1].round(4).tolist()],
            "bbox_max_diff": float(np.abs(np.array([vb.min(0), vb.max(0)]) - stl.bounds).max().round(4)),
        }
    print(json.dumps(summary, indent=1))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "models/assets/ur10")
