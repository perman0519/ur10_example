"""Convert the official meshes of the mobile manipulator to small OBJ/STL files for MuJoCo and the web page.

Usage:
    python3 -I tools/convert_mobile_meshes.py ur7e   <Universal_Robots_ROS2_Description> models/assets/ur7e
    python3 -I tools/convert_mobile_meshes.py mir250 <mir_robot>                         models/assets/mir250
    python3 -I tools/convert_mobile_meshes.py cb5    <1005703_A.step>                    models/assets/cb5

Needs trimesh, meshoptimizer, pyyaml and pycollada. cb5 also needs cadquery-ocp.
"""
import json
import shutil
import sys
from pathlib import Path

import meshoptimizer
import numpy as np
import trimesh
import yaml

CREASE = np.radians(38)


def clean(mesh, digits=6):
    mesh = trimesh.Trimesh(mesh.vertices, mesh.faces, process=False)
    mesh.merge_vertices(merge_norm=True, merge_tex=True, digits_vertex=digits)
    mesh.update_faces(mesh.nondegenerate_faces())
    mesh.update_faces(mesh.unique_faces())
    mesh.remove_unreferenced_vertices()
    return mesh


def simplify(mesh, error):
    mesh = clean(mesh)
    vertices = mesh.vertices.astype(np.float32)
    indices = mesh.faces.astype(np.uint32).ravel()
    kept = np.zeros_like(indices)
    count = meshoptimizer.simplify(
        kept, indices, vertices, target_index_count=36, target_error=error,
        options=meshoptimizer.SIMPLIFY_ERROR_ABSOLUTE | meshoptimizer.SIMPLIFY_PRUNE)
    return clean(trimesh.Trimesh(vertices, kept[:count].reshape(-1, 3), process=False))


def join(meshes):
    return trimesh.util.concatenate([trimesh.Trimesh(m.vertices, m.faces, process=False) for m in meshes])


def write_obj(mesh, path):
    faces, normals = mesh.faces, mesh.face_normals
    weighted = normals * mesh.area_faces[:, None]
    around = [[] for _ in range(len(mesh.vertices))]
    for face, corners in enumerate(faces):
        for vertex in corners:
            around[vertex].append(face)
    lines = [f"v {x:.5f} {y:.5f} {z:.5f}" for x, y, z in mesh.vertices]
    seen, numbered = {}, []
    for face, corners in enumerate(faces):
        row = []
        for vertex in corners:
            near = around[vertex]
            smooth = [other for other in near if normals[other] @ normals[face] > np.cos(CREASE)] or [face]
            normal = weighted[smooth].sum(0)
            length = np.linalg.norm(normal)
            key = tuple(np.round(normal / length if length else normals[face], 3) + 0.0)
            row.append(f"{vertex + 1}//{seen.setdefault(key, len(seen) + 1)}")
        numbered.append("f " + " ".join(row))
    lines += [f"vn {x:.3f} {y:.3f} {z:.3f}" for x, y, z in seen]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines + numbered) + "\n")


def ur7e(source, root):
    names = {(125, 173, 204): "blue", (71, 71, 71): "grey", (8, 8, 8): "black", (209, 209, 209): "light"}
    summary = {}
    for link in ["base", "shoulder", "upperarm", "forearm", "wrist1", "wrist2", "wrist3"]:
        scene = trimesh.load(source / "meshes/ur5e/visual" / f"{link}.dae", force="scene")
        parts = {}
        for part in scene.dump():
            parts.setdefault(names[tuple(int(value) for value in part.visual.material.main_color[:3])], []).append(part)
        for name, meshes in parts.items():
            whole = join(meshes)
            small = simplify(whole, 0.0001 if name == "blue" else 0.0002)
            write_obj(small, root / "visual" / f"{link}_{name}.obj")
            summary[f"{link}_{name}"] = [len(whole.faces), len(small.faces)]
        (root / "collision").mkdir(parents=True, exist_ok=True)
        hull = trimesh.load(source / "meshes/ur5e/collision" / f"{link}.stl").convex_hull
        simplify(hull, 0.0008).convex_hull.export(root / "collision" / f"{link}.stl")
    shutil.copy(source / "LICENSE", root / "LICENSE")
    (root.parent.parent / "ur7e.xml").write_text(ur7e_model(source / "config/ur7e", sorted((root / "visual").glob("*.obj"))))
    return summary


def ur7e_model(config, meshes):
    class Loader(yaml.SafeLoader):
        pass

    Loader.add_constructor("!degrees", lambda loader, node: np.radians(float(loader.construct_scalar(node))))
    read = lambda name: yaml.load((config / f"{name}.yaml").read_text(), Loader)
    joints = read("default_kinematics")["kinematics"]
    limits = read("joint_limits")["joint_limits"]
    physical = read("physical_parameters")["inertia_parameters"]
    looks = read("visual_parameters")["mesh_files"]
    row = lambda values: " ".join(f"{value + 0.0:.9g}" for value in values)
    place = lambda frame: f'pos="{row(frame[axis] for axis in "xyz")}" euler="{row(frame[angle] for angle in ("roll", "pitch", "yaw"))}"'
    chain = [
        ("base", "base_link_inertia", None, None), ("shoulder", "shoulder_link", "shoulder", "shoulder_pan_joint"),
        ("upper_arm", "upper_arm_link", "upper_arm", "shoulder_lift_joint"), ("forearm", "forearm_link", "forearm", "elbow_joint"),
        ("wrist_1", "wrist_1_link", "wrist_1", "wrist_1_joint"), ("wrist_2", "wrist_2_link", "wrist_2", "wrist_2_joint"),
        ("wrist_3", "wrist_3_link", "wrist_3", "wrist_3_joint"),
    ]
    lines = []
    for depth, (link, body, frame, joint) in enumerate(chain):
        pad = "    " + "  " * depth
        lines.append(f'{pad}<body name="{body}"{" " + place(joints[frame]) if frame else ""}>')
        if joint:
            limit = limits[joint]
            lines.append(f'{pad}  <joint name="{joint}" range="{row([limit["min_position"], limit["max_position"]])}"/>')
            cog, turn, tensor = (physical[key][name] for key, name in (("center_of_mass", f"{link}_cog"), ("rotation", link), ("tensor", link)))
            spin = trimesh.transformations.euler_matrix(turn["roll"], turn["pitch"], turn["yaw"], "sxyz")[:3, :3]
            entry = lambda a, b: tensor["i" + "".join(sorted("xyz"[a] + "xyz"[b]))]
            inertia = spin @ np.array([[entry(a, b) for b in range(3)] for a in range(3)]) @ spin.T
            full = [inertia[a, b] for a, b in ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2))]
            lines.append(f'{pad}  <inertial pos="{row(cog[axis] for axis in "xyz")}" mass="{physical[link + "_mass"]}" fullinertia="{row(np.round(full, 8))}"/>')
        else:
            lines.append(f'{pad}  <inertial pos="0 0 0.05" mass="{physical["base_mass"]}" diaginertia="0.0061 0.0061 0.0067"/>')
        name = Path(looks[link]["collision"]["mesh"]["path"]).stem
        offset = place(looks[link]["mesh_offset"])
        for mesh in meshes:
            part, _, colour = mesh.stem.partition("_")
            if part == name:
                lines.append(f'{pad}  <geom class="visual" mesh="{mesh.stem}" material="ur_{colour}" {offset}/>')
        lines.append(f'{pad}  <geom class="collision" mesh="{name}_c" {offset}/>')
        if link == "wrist_3":
            lines.append(f'{pad}  <site name="tool0"/>')
    lines += ["    " + "  " * depth + "</body>" for depth in reversed(range(len(chain)))]
    parts = sorted({mesh.stem.partition("_")[0] for mesh in meshes})
    assets = [f'    <mesh name="{mesh.stem}" file="visual/{mesh.name}" inertia="shell"/>' for mesh in meshes]
    assets += [f'    <mesh name="{part}_c" file="collision/{part}.stl"/>' for part in parts]
    joined = lambda items: "\n".join(items)
    return f"""<!--
  Generated by tools/convert_mobile_meshes.py from config/ur7e and the meshes it names (meshes/ur5e)
  in github.com/UniversalRobots/Universal_Robots_ROS2_Description (BSD-3-Clause), see assets/ur7e/LICENSE.
  Nominal kinematics, not the calibration of one robot. Visual geoms: group 2. Collision geoms: group 3.
-->
<mujoco model="ur7e">
  <compiler angle="radian" eulerseq="XYZ" autolimits="true" meshdir="assets/ur7e"/>

  <default>
    <joint axis="0 0 1" damping="2" armature="0.1"/>
    <default class="visual">
      <geom type="mesh" contype="0" conaffinity="0" group="2" mass="0"/>
    </default>
    <default class="collision">
      <geom type="mesh" group="3" mass="0" rgba="0.9 0.3 0.3 0.4"/>
    </default>
  </default>

  <asset>
    <material name="ur_blue" rgba="0.490 0.678 0.800 1" specular="0.3"/>
    <material name="ur_grey" rgba="0.278 0.278 0.278 1" specular="0.3"/>
    <material name="ur_black" rgba="0.031 0.031 0.031 1" specular="0.1"/>
    <material name="ur_light" rgba="0.820 0.820 0.820 1" specular="0.6"/>
{joined(assets)}
  </asset>

  <worldbody>
{joined(lines)}
  </worldbody>
</mujoco>
"""


def mir250(source, root):
    folder = source / "mir_description/meshes"
    load = lambda path: trimesh.load(folder / path)
    whole = clean(load("visual/mir_250_base.stl"))
    parts = {"cover": [], "bumper": [], "plate": [], "marker": [], "core": []}
    for part in whole.split(only_watertight=False):
        (x0, y0, z0), (x1, y1, z1) = part.bounds
        if len(part.faces) < 4:
            continue
        if z0 > 0.29:
            parts["plate"].append(part)
        elif z0 > 0.27:
            parts["bumper"].append(part)
        elif z1 < 0.16 and x0 > 0.34:
            parts["marker"].append(part)
        elif len(part.faces) == 12:
            parts["core"].append(part)
        else:
            parts["cover"].append(part)
    summary = {}
    for name, meshes in parts.items():
        small = simplify(join(meshes), 0.0004)
        write_obj(small, root / "visual" / f"{name}.obj")
        summary[name] = [sum(len(mesh.faces) for mesh in meshes), len(small.faces)]
    for name, path in [("caster", "visual/caster_wheel_base.stl"), ("scanner", "visual/sick_lms-100.stl")]:
        mesh = load(path)
        small = simplify(mesh, 0.0008)
        write_obj(small, root / "visual" / f"{name}.obj")
        summary[name] = [len(mesh.faces), len(small.faces)]
    shutil.copy(source / "LICENSE", root / "LICENSE")
    return summary


def tessellate(path):
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.Quantity import Quantity_Color
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SHELL
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool
    from OCP.collections import Sequence_TDF_Label

    document = TDocStd_Document(TCollection_ExtendedString("box"))
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(True)
    reader.ReadFile(str(path))
    reader.Transfer(document)
    shapes = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    colours = XCAFDoc_DocumentTool.ColorTool_s(document.Main())
    labels = Sequence_TDF_Label()
    shapes.GetFreeShapes(labels)
    shape = shapes.GetShape_s(labels.Value(1))
    BRepMesh_IncrementalMesh(shape, 0.3, False, 0.5, True)
    shells = TopExp_Explorer(shape, TopAbs_SHELL)
    while shells.More():
        vertices, triangles, paint = [], [], None
        faces = TopExp_Explorer(shells.Current(), TopAbs_FACE)
        while faces.More():
            face, place = TopoDS.Face(faces.Current()), TopLoc_Location()
            grid = BRep_Tool.Triangulation_s(face, place)
            colour = Quantity_Color()
            if paint is None and colours.GetColor(face, XCAFDoc_ColorType.XCAFDoc_ColorSurf, colour):
                paint = (colour.Red(), colour.Green(), colour.Blue())
            if grid:
                first, turned = len(vertices), face.Orientation() == TopAbs_REVERSED
                for index in range(1, grid.NbNodes() + 1):
                    point = grid.Node(index).Transformed(place.Transformation())
                    vertices.append((point.X(), point.Y(), point.Z()))
                for index in range(1, grid.NbTriangles() + 1):
                    a, b, c = (first + corner - 1 for corner in grid.Triangle(index).Get())
                    triangles.append((a, c, b) if turned else (a, b, c))
            faces.Next()
        if triangles:
            yield trimesh.Trimesh(np.array(vertices) / 1000, triangles, process=False), paint or (0.7, 0.7, 0.7)
        shells.Next()


def cb5(source, root):
    groups = {"housing": [], "dark": [], "connector": [], "yellow": [], "green": []}
    kept = 0
    for mesh, (red, green, blue) in tessellate(source):
        size = mesh.bounds[1] - mesh.bounds[0]
        if max(size) < 0.009:
            continue
        kept += 1
        if red > 0.9 and green > 0.9 and blue < 0.2:
            group = "yellow"
        elif green > red + 0.2 and green > blue + 0.2:
            group = "green"
        elif max(red, green, blue) < 0.5:
            group = "dark"
        elif blue > red + 0.15:
            group = "connector"
        else:
            group = "housing"
        groups[group].append(mesh)
    whole = np.vstack([mesh.vertices for meshes in groups.values() for mesh in meshes])
    low, high = whole.min(0), whole.max(0)
    centre = np.array([*((low + high) / 2)[:2], low[2]])
    summary = {"envelope_mm": ((high - low) * 1000).round(1).tolist(), "shells": kept}
    for name, meshes in groups.items():
        mesh = join(meshes)
        mesh.vertices = mesh.vertices - centre
        small = simplify(mesh, 0.0005)
        write_obj(small, root / "visual" / f"{name}.obj")
        summary[name] = [len(mesh.faces), len(small.faces)]
    return summary


if __name__ == "__main__":
    kind, source, root = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3])
    print(json.dumps({"ur7e": ur7e, "mir250": mir250, "cb5": cb5}[kind](source, root), indent=1))
