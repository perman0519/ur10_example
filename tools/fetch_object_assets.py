"""Download 3-D models for the objects vision_yolo.py can detect -> models/assets/objects/

    python tools/fetch_object_assets.py          (about 120 MB download, once)

Sources (both CC BY 4.0, attribution in models/assets/objects/manifest.json):
  * YCB object set, Google 16k textured scans      https://www.ycbbenchmarks.com
  * Google Scanned Objects, MuJoCo conversion      https://github.com/kevinzakka/mujoco_scanned_objects
Classes with no scan in either set get a simple shape built from MuJoCo primitives (see PRIMITIVES).

For every mesh the manifest stores how to place it so that its bottom centre is the object origin and its
longest horizontal side lies along x (the yaw that vision_yolo.py reports is the long side).
mujoco_control.py loads the manifest and shows each detected object with its model.
"""
import io
import json
import shutil
import tarfile
import urllib.request
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "models" / "assets" / "objects"
YCB = "http://ycb-benchmarks.s3-website-us-east-1.amazonaws.com/data/google/{}_google_16k.tgz"
GSO = "https://raw.githubusercontent.com/kevinzakka/mujoco_scanned_objects/main/models/{}/{}"

# COCO class -> ("ycb", id) | ("gso", folder)
SCANS = {
    "cup": ("ycb", "025_mug"),
    "bowl": ("ycb", "024_bowl"),
    "bottle": ("ycb", "006_mustard_bottle"),
    "scissors": ("ycb", "037_scissors"),
    "fork": ("ycb", "030_fork"),
    "spoon": ("ycb", "031_spoon"),
    "knife": ("ycb", "032_knife"),
    "apple": ("ycb", "013_apple"),
    "orange": ("ycb", "017_orange"),
    "banana": ("ycb", "011_banana"),
    "sports ball": ("ycb", "056_tennis_ball"),
    "mouse": ("gso", "Razer_Abyssus_Ambidextrous_Gaming_Mouse"),
    "keyboard": ("gso", "Kanex_MultiSync_Wireless_Keyboard"),
    "book": ("gso", "Eat_to_Live_The_Amazing_NutrientRich_Program_for_Fast_and_Sustained_Weight_Loss_Revised_Edition_Book"),
    "clock": ("gso", "Crosley_Alarm_Clock_Vintage_Metal"),
    "laptop": ("gso", "Travel_Mate_P_series_Notebook"),
    "teddy bear": ("gso", "Lovable_Huggable_Cuddly_Boutique_Teddy_Bear_Beige"),
    "sandwich": ("gso", "SANDWICH_MEAL"),
    "vase": ("gso", "Sapota_Threshold_4_Ceramic_Round_Planter_Red"),
}
# no scan available: MuJoCo primitives, object frame = bottom centre, long side along x (metres)
PRIMITIVES = {
    "cell phone": [{"type": "box", "size": [0.074, 0.036, 0.004], "pos": [0, 0, 0.004], "rgba": [0.1, 0.1, 0.12, 1]},
                   {"type": "box", "size": [0.068, 0.032, 0.0005], "pos": [0, 0, 0.0082], "rgba": [0.15, 0.25, 0.4, 1]}],
    "remote": [{"type": "box", "size": [0.09, 0.025, 0.01], "pos": [0, 0, 0.01], "rgba": [0.08, 0.08, 0.08, 1]},
               {"type": "cylinder", "size": [0.006, 0.002], "pos": [0.07, 0, 0.021], "rgba": [0.8, 0.1, 0.1, 1]}],
    "wine glass": [{"type": "cylinder", "size": [0.035, 0.002], "pos": [0, 0, 0.002], "rgba": [0.85, 0.9, 0.95, 0.5]},
                   {"type": "cylinder", "size": [0.004, 0.045], "pos": [0, 0, 0.049], "rgba": [0.85, 0.9, 0.95, 0.5]},
                   {"type": "ellipsoid", "size": [0.04, 0.04, 0.05], "pos": [0, 0, 0.14], "rgba": [0.85, 0.9, 0.95, 0.4]}],
    "carrot": [{"type": "capsule", "size": [0.015, 0.07], "pos": [0, 0, 0.015], "euler": [0, 1.5708, 0],
                "rgba": [0.95, 0.45, 0.05, 1]},
               {"type": "ellipsoid", "size": [0.025, 0.012, 0.008], "pos": [0.095, 0, 0.018], "rgba": [0.2, 0.6, 0.15, 1]}],
    "broccoli": [{"type": "cylinder", "size": [0.012, 0.03], "pos": [0, 0, 0.03], "rgba": [0.55, 0.75, 0.35, 1]},
                 {"type": "sphere", "size": [0.04], "pos": [0, 0, 0.085], "rgba": [0.15, 0.45, 0.12, 1]},
                 {"type": "sphere", "size": [0.028], "pos": [0.035, 0, 0.075], "rgba": [0.15, 0.5, 0.12, 1]},
                 {"type": "sphere", "size": [0.028], "pos": [-0.035, 0, 0.075], "rgba": [0.15, 0.5, 0.12, 1]}],
    "donut": [{"type": "sphere", "size": [0.016], "pos": [0.034 * np.cos(a), 0.034 * np.sin(a), 0.016],
               "rgba": [0.85, 0.6, 0.35, 1]} for a in np.linspace(0, 2 * np.pi, 16, endpoint=False)],
    "toothbrush": [{"type": "capsule", "size": [0.007, 0.07], "pos": [-0.015, 0, 0.007], "euler": [0, 1.5708, 0],
                    "rgba": [0.2, 0.5, 0.9, 1]},
                   {"type": "box", "size": [0.012, 0.006, 0.008], "pos": [0.07, 0, 0.018], "rgba": [0.95, 0.95, 0.95, 1]}],
    "cake": [{"type": "cylinder", "size": [0.08, 0.035], "pos": [0, 0, 0.035], "rgba": [0.95, 0.85, 0.7, 1]},
             {"type": "cylinder", "size": [0.081, 0.006], "pos": [0, 0, 0.074], "rgba": [0.95, 0.55, 0.65, 1]}],
}
CLASSES = ["cell phone", "mouse", "remote", "keyboard", "book", "scissors", "clock", "laptop",
           "cup", "bottle", "wine glass", "bowl", "fork", "knife", "spoon", "vase",
           "apple", "orange", "banana", "carrot", "broccoli", "donut", "sandwich", "cake",
           "sports ball", "teddy bear", "toothbrush"]


def slug(name):
    return name.replace(" ", "_")


def get(url):
    with urllib.request.urlopen(url, timeout=120) as r:
        return r.read()


def read_obj_vertices(path):
    v = [line.split()[1:4] for line in path.read_text(errors="ignore").splitlines() if line.startswith("v ")]
    return np.array(v, float)


def placement(vertices):
    """geom pos/quat that put the mesh bottom-centre at the origin with the long side along x."""
    xy = vertices[:, :2] - vertices[:, :2].mean(0)
    evals, evecs = np.linalg.eigh(np.cov(xy.T))
    major = evecs[:, np.argmax(evals)]
    ang = -np.arctan2(major[1], major[0])  # rotate the major axis onto +x
    c, s = np.cos(ang), np.sin(ang)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    v = vertices @ R.T
    lo, hi = v.min(0), v.max(0)
    centre = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]])
    quat = [np.cos(ang / 2), 0, 0, np.sin(ang / 2)]
    return (-centre).tolist(), quat, (hi - lo).tolist()


def fetch_ycb(obj_id, dst):
    data = get(YCB.format(obj_id))
    with tarfile.open(fileobj=io.BytesIO(data)) as tf:
        for m in tf.getmembers():
            name = Path(m.name).name
            if m.isfile() and name in ("textured.obj", "texture_map.png"):
                (dst / ("mesh.obj" if name.endswith(".obj") else "texture.png")).write_bytes(
                    tf.extractfile(m).read())
    return "YCB object set (Calli et al.), CC BY 4.0", f"https://www.ycbbenchmarks.com ({obj_id})"


def fetch_gso(folder, dst):
    (dst / "mesh.obj").write_bytes(get(GSO.format(folder, "model.obj")))
    (dst / "texture.png").write_bytes(get(GSO.format(folder, "texture.png")))
    return ("Google Scanned Objects (Google Research), CC BY 4.0; MuJoCo conversion by K. Zakkas (MIT)",
            f"https://github.com/kevinzakka/mujoco_scanned_objects/tree/main/models/{folder}")


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    manifest = {}
    for cls in CLASSES:
        if cls in PRIMITIVES:
            parts = [{k: (np.round(v, 5).tolist() if isinstance(v, (list, np.ndarray)) else v) for k, v in p.items()}
                     for p in PRIMITIVES[cls]]
            manifest[cls] = {"kind": "primitive", "parts": parts, "source": "simple shape (no scan available)"}
            print(f"{cls:12s} primitive")
            continue
        src, ident = SCANS[cls]
        dst = OUT / slug(cls)
        dst.mkdir(exist_ok=True)
        if not (dst / "mesh.obj").exists() or not (dst / "texture.png").exists():
            print(f"{cls:12s} downloading {src} {ident} ...", flush=True)
            try:
                lic, url = fetch_ycb(ident, dst) if src == "ycb" else fetch_gso(ident, dst)
            except Exception as e:  # keep going: this class falls back to the plain box in mujoco_control
                print(f"   FAILED: {e}")
                shutil.rmtree(dst, ignore_errors=True)
                continue
            (dst / "SOURCE.txt").write_text(f"{lic}\n{url}\n")
        lic, url = (dst / "SOURCE.txt").read_text().splitlines()[:2]
        pos, quat, size = placement(read_obj_vertices(dst / "mesh.obj"))
        manifest[cls] = {"kind": "mesh", "dir": slug(cls), "pos": pos, "quat": quat,
                         "size": np.round(size, 4).tolist(), "source": lic, "url": url}
        print(f"{cls:12s} mesh {np.round(np.array(size) * 1000).astype(int)} mm")
    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=1))
    print("wrote", OUT / "manifest.json")


if __name__ == "__main__":
    main()
