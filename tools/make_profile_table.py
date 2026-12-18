"""Aluminium-profile table the UR10 stands on -> OBJ meshes + models/profile_table.xml (+ optional GLB with the robot).

    python tools/make_profile_table.py                  # 750 x 800 mm top, 0.79 m high
    python tools/make_profile_table.py --height 1.0
    python tools/make_profile_table.py --glb out/ur10_on_table.glb

Frame: robot base (z = 0 is the table top). Measurements behind the defaults: README "프로파일 테이블".
"""
import argparse
from pathlib import Path

import numpy as np

MODELS = Path(__file__).resolve().parent.parent / "models"
P = 0.040  # profile pitch
LEG = 0.080
SLAB = 0.020
HOME = [0, -np.pi / 2, 0, -np.pi / 2, 0, 0]


class Mesh:
    def __init__(self):
        self.quads = []

    def extrude(self, cells, axis, a, b, origin):
        """Extrude 2D cells (u0, u1, v0, v1) from a to b along axis 0/1/2; shared cell walls are dropped."""
        faces = {}
        for u0, u1, v0, v1 in cells:
            ring = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]
            for p, q in zip(ring, ring[1:] + ring[:1]):
                if (q, p) in faces:
                    del faces[q, p]
                else:
                    faces[p, q] = [(*p, a), (*q, a), (*q, b), (*p, b)]
            self.add([(*p, b) for p in ring], axis, origin)
            self.add([(*p, a) for p in ring[::-1]], axis, origin)
        for quad in faces.values():
            self.add(quad, axis, origin)

    def add(self, quad, axis, origin):
        q = np.array(quad)
        self.quads.append(np.roll(q, axis + 1, axis=1) + origin)

    def write(self, path):
        lines = []
        for q in self.quads:
            lines += ["v %.5f %.5f %.5f" % tuple(p) for p in q]
        for q in self.quads:
            n = np.cross(q[1] - q[0], q[2] - q[0])
            lines.append("vn %.4f %.4f %.4f" % tuple(n / np.linalg.norm(n)))
        for i in range(len(self.quads)):
            v = [f"{4 * i + k}//{i + 1}" for k in (1, 2, 3, 4)]
            lines += [f"f {v[0]} {v[1]} {v[2]}", f"f {v[0]} {v[2]} {v[3]}"]
        path.write_text("\n".join(lines) + "\n")


def section(w, h, sides="udlr"):
    """Cells of a w x h T-slot section centred on 0, one 8 mm slot per 40 mm on the given sides."""
    def cuts(size, has_lo, has_hi):
        c = {-size / 2, size / 2}
        n = round(size / P)
        for k in range(n):
            m = (k + 0.5) * P - size / 2
            c |= {m - 0.010, m - 0.004, m + 0.004, m + 0.010}
        for on, s in ((has_lo, -1), (has_hi, 1)):
            if on:
                c |= {s * (size / 2 - d) for d in (0.0045, 0.0125)}
        return sorted({round(x, 5) for x in c})

    def slot(along, depth, size):
        m = (along + size / 2) % P - P / 2
        return abs(m) < (0.004 if depth < 0.0045 else 0.010) and depth < 0.0125

    us = cuts(w, "l" in sides, "r" in sides) if h >= P else sorted({*cuts(w, False, False)})
    vs = cuts(h, "d" in sides, "u" in sides) if h >= P else [-h / 2, h / 2 - 0.0125, h / 2 - 0.0045, h / 2]
    cells = []
    for u0, u1 in zip(us, us[1:]):
        for v0, v1 in zip(vs, vs[1:]):
            u, v = (u0 + u1) / 2, (v0 + v1) / 2
            if ("u" in sides and slot(u, h / 2 - v, w)) or ("d" in sides and slot(u, v + h / 2, w)) \
                    or ("r" in sides and slot(v, w / 2 - u, h)) or ("l" in sides and slot(v, u + w / 2, h)):
                continue
            cells.append((u0, u1, v0, v1))
    return cells


def build(width, depth, height, shelf):
    """Local frame: centre of the top surface, x = depth, y = width."""
    alu, caps = Mesh(), Mesh()
    beam, leg, slat = section(P, P), section(LEG, LEG), section(P, SLAB, "u")
    swap = [(v0, v1, u0, u1) for u0, u1, v0, v1 in slat]
    X, Y = depth / 2, width / 2

    def level(top, inset):
        for s in (-1, 1):
            alu.extrude(beam, 0, -X + inset, X - inset, [0, s * (Y - P / 2), top - P / 2])
            alu.extrude(beam, 1, -Y + max(inset, P), Y - max(inset, P), [s * (X - P / 2), 0, top - P / 2])
        n = round((depth - 2 * P) / P)
        for k in range(n):
            x = (k + 0.5) * (depth - 2 * P) / n - X + P
            y = Y - (LEG if inset and abs(x) > X - LEG else P)
            alu.extrude(swap, 1, -y, y, [x, 0, top - SLAB / 2])

    level(0.0, 0.0)
    level(shelf - height, LEG)
    for sx in (-1, 1):
        for sy in (-1, 1):
            alu.extrude(leg, 2, -height, -P, [sx * (X - LEG / 2), sy * (Y - LEG / 2), 0])
            h = P / 2
            caps.extrude([(-h, h, -h, h)], 0, 0, 0.003, [sx * X - (0.003 if sx < 0 else 0), sy * (Y - h), -h])
    return alu, caps


def collision_boxes(width, depth, height, shelf):
    """name -> (centre, half size) in the table frame."""
    X, Y, h = depth / 2, width / 2, LEG / 2
    boxes = {"top": ((0, 0, -P / 2), (X, Y, P / 2)),
             "shelf": ((0, 0, shelf - height - P / 2), (X, Y, P / 2))}
    for nx, sx in (("front", -1), ("back", 1)):
        for ny, sy in (("left", 1), ("right", -1)):
            boxes[f"leg_{nx}_{ny}"] = ((sx * (X - h), sy * (Y - h), -(height + P) / 2), (h, h, (height - P) / 2))
    return boxes


def mjcf(a):
    vec = lambda v: " ".join(f"{x:g}" for x in v)
    boxes = "\n".join(f'      <geom name="{n}" class="table_collision" pos="{vec(p)}" size="{vec(s)}"/>'
                      for n, (p, s) in collision_boxes(a.width, a.depth, a.height, a.shelf).items())
    return f"""<!-- Generated by tools/make_profile_table.py: edit the arguments there, not this file. -->
<mujoco model="profile_table">
  <compiler angle="degree" meshdir="assets/table"/>

  <default>
    <default class="table_collision">
      <!-- same filter bits and 3 cm clearance as the obstacles in workspace.xml -->
      <geom type="box" rgba="0.85 0.55 0.2 0.35" contype="2" conaffinity="2" margin="0.03" group="3"/>
    </default>
  </default>

  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1=".2 .3 .4" rgb2=".1 .15 .2" width="512" height="512"/>
    <material name="grid" texture="grid" texrepeat="8 8"/>
    <material name="aluminum" rgba="0.74 0.76 0.77 1" specular="0.6" shininess="0.5"/>
    <material name="cap" rgba="0.45 0.46 0.47 1" specular="0.3" shininess="0.3"/>
    <mesh name="aluminum" file="aluminum.obj"/>
    <mesh name="caps" file="caps.obj"/>
  </asset>

  <worldbody>
    <body name="profile_table" pos="{a.x:g} {a.y:g} {a.z:g}" euler="0 0 {a.yaw:g}">
      <geom name="table" type="mesh" mesh="aluminum" material="aluminum" contype="0" conaffinity="0" group="2"/>
      <geom name="table_caps" type="mesh" mesh="caps" material="cap" contype="0" conaffinity="0" group="2"/>
      <geom name="floor" type="plane" pos="0 0 {-a.height:g}" size="3 3 0.1" material="grid" contype="0" conaffinity="0"/>
{boxes}
    </body>
  </worldbody>
</mujoco>
"""


def export_glb(path):
    import mujoco
    import trimesh

    m = mujoco.MjModel.from_xml_path(str(MODELS / "ur10_table_scene.xml"))
    d = mujoco.MjData(m)
    d.qpos[:6] = HOME
    mujoco.mj_forward(m, d)
    scene = trimesh.Scene()
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_group[g] != 2:
            continue
        i = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[i]:][:m.mesh_vertnum[i]]
        f = m.mesh_face[m.mesh_faceadr[i]:][:m.mesh_facenum[i]]
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g]
        metal = 0.8 if m.geom(g).name == "table" else 0.1
        mat = trimesh.visual.material.PBRMaterial(baseColorFactor=m.mat_rgba[m.geom_matid[g]],
                                                  metallicFactor=metal, roughnessFactor=0.45)
        mesh = trimesh.Trimesh(v @ T[:3, :3].T + T[:3, 3], f, process=False)
        mesh.unmerge_vertices()
        mesh.visual = trimesh.visual.TextureVisuals(material=mat)
        scene.add_geometry(mesh, node_name=m.mesh(i).name)
    scene.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))
    path.parent.mkdir(parents=True, exist_ok=True)
    scene.export(path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--width", type=float, default=0.75, help="along robot y (m)")
    ap.add_argument("--depth", type=float, default=0.80, help="along robot x (m)")
    ap.add_argument("--height", type=float, default=0.79, help="floor to table top (m)")
    ap.add_argument("--shelf", type=float, default=0.12, help="floor to lower shelf top (m)")
    ap.add_argument("--x", type=float, default=-0.220, help="table centre in the robot base frame (m)")
    ap.add_argument("--y", type=float, default=-0.033)
    ap.add_argument("--z", type=float, default=-0.0065, help="middle of the table top, measured with the wrist camera")
    ap.add_argument("--yaw", type=float, default=-1.0, help="deg")
    ap.add_argument("--glb", type=Path, help="also export robot + table as one GLB")
    a = ap.parse_args()

    out = MODELS / "assets" / "table"
    out.mkdir(parents=True, exist_ok=True)
    alu, caps = build(a.width, a.depth, a.height, a.shelf)
    alu.write(out / "aluminum.obj")
    caps.write(out / "caps.obj")
    (MODELS / "profile_table.xml").write_text(mjcf(a))
    print(f"table {a.width * 1000:.0f} x {a.depth * 1000:.0f} x {a.height * 1000:.0f} mm, {2 * len(alu.quads)} triangles")
    if a.glb:
        export_glb(a.glb)
        print(a.glb)


if __name__ == "__main__":
    main()
