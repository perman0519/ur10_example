"""Labelled pictures -> YOLO segmentation dataset.

    python training/build.py out/dataset/raw out/dataset/box out/dataset/yolo [--synthetic 900]

The last folder is the result, the others hold labelled pictures (label.py: mouse alone, label_box.py: mouse and box).

Real pictures are cropped the way the classifier looks at them (table area of the C920, surroundings of the object in
the D435i). Synthetic ones move a cut-out mouse over the empty table with the true perspective of the camera.
Every fifth mouse position is kept for validation; synthetic pictures are made from training cut-outs only.
"""
import argparse
import json
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from label import HEIGHT, TABLE_X, TABLE_Y, fit_markers, views  # noqa: E402
from table import table_area  # noqa: E402


CLASSES = ("mouse", "box")


def area(camera, shape, rng=None):
    x0, y0, x1, y1 = table_area([m[:2] for m in fit_markers().values()], camera, shape)
    if rng is not None:
        p = rng.integers(-15, 110, 4)
        x0, y0, x1, y1 = max(0, x0 - p[0]), max(0, y0 - p[1]), min(shape[1], x1 + p[2]), min(shape[0], y1 + p[3])
    return x0, y0, x1, y1


def clip(outline, box):
    """Outline inside the crop (crop pixels); None if less than 60 % of it is left."""
    x0, y0, x1, y1 = box
    frame = np.float32([[0, 0], [x1 - x0, 0], [x1 - x0, y1 - y0], [0, y1 - y0]])
    poly = cv2.convexHull(np.float32(outline) - np.float32([x0, y0]))
    size, part = cv2.intersectConvexConvex(poly, frame)
    return part[:, 0] if size > 0.6 * cv2.contourArea(poly) else None


def touches(outline, box):
    x0, y0, x1, y1 = box
    frame = np.float32([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    return cv2.intersectConvexConvex(cv2.convexHull(np.float32(outline)), frame)[0] > 4


class Writer:
    def __init__(self, out):
        self.out, self.n = out, {"train": 0, "val": 0}
        for split in self.n:
            for kind in ("images", "labels"):
                (out / kind / split).mkdir(parents=True)

    def add(self, split, image, outlines):
        name = f"{self.n[split]:05d}"
        self.n[split] += 1
        h, w = image.shape[:2]
        cv2.imwrite(str(self.out / "images" / split / (name + ".jpg")), image, [cv2.IMWRITE_JPEG_QUALITY, 94])
        lines = [f"{kind} " + " ".join(f"{v:.5f}" for v in (np.asarray(o) / [w, h]).clip(0, 1).ravel()) for kind, o in outlines]
        (self.out / "labels" / split / (name + ".txt")).write_text("\n".join(lines))


def crops(writer, split, image, outlines, name, camera, rng, many):
    boxes = [area(camera, image.shape)] + [area(camera, image.shape, rng) for _ in range(many)]
    if name == "c920" and many:
        boxes.append((0, 0, image.shape[1], image.shape[0]))
    if name == "d435i":
        for _, o in outlines:
            x, y, w, h = cv2.boundingRect(np.int32(o))
            for context in ((2.5,) if not many else (2.0, 2.5, 3.2)):
                s, jitter = max(w, h) * context / 2, rng.uniform(-0.15, 0.15, 2) * max(w, h) * bool(many)
                cx, cy = np.array([x + w / 2, y + h / 2]) + jitter
                boxes.append(tuple(int(v) for v in (max(0, cx - s), max(0, cy - s), min(image.shape[1], cx + s), min(image.shape[0], cy + s))))
    for b in boxes:
        parts = [(kind, clip(o, b)) for kind, o in outlines if touches(o, b)]
        if all(p is not None for _, p in parts):
            writer.add(split, image[b[1]:b[3], b[0]:b[2]], parts)


def move(image, outline, camera, rng, empty):
    """The mouse cut from `image`, put somewhere else on `empty`."""
    flat = camera.on_plane(outline, HEIGHT)
    middle = (flat.min(0) + flat.max(0)) / 2
    target = rng.uniform((TABLE_X[0] + 0.03, TABLE_Y[0] + 0.04), (TABLE_X[1] - 0.03, TABLE_Y[1] - 0.04))
    turn = rng.uniform(-0.7, 0.7) + (np.pi if rng.random() < 0.15 else 0)
    c, s = np.cos(turn), np.sin(turn)
    square = middle + 0.06 * np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
    there = (square - middle) @ np.array([[c, s], [-s, c]]) + target
    lift = lambda p: camera.project(np.c_[p, np.full(len(p), HEIGHT)]).astype(np.float32)
    H = cv2.getPerspectiveTransform(lift(square), lift(there))
    h, w = image.shape[:2]
    mask = cv2.fillPoly(np.zeros((h, w), np.uint8), [np.int32(outline)], 255)
    mask = cv2.erode(mask, np.ones((3, 3), np.uint8))
    mask = cv2.GaussianBlur(cv2.warpPerspective(mask, H, (w, h)), (3, 3), 0).astype(float)[..., None] / 255
    new = cv2.perspectiveTransform(np.float32(outline).reshape(-1, 1, 2), H)[:, 0]
    if (new.min(0) < 0).any() or (new.max(0) > [w - 1, h - 1]).any():
        return None
    shadow = cv2.GaussianBlur(cv2.fillPoly(np.zeros((h, w), np.float32), [np.int32(new + [0, 3])], 1), (0, 0), 7)
    ground = empty * (1 - 0.35 * shadow[..., None])
    mouse = np.clip(cv2.warpPerspective(image, H, (w, h)).astype(float) * rng.uniform(0.8, 1.25), 0, 255)
    return (mouse * mask + ground * (1 - mask)).astype(np.uint8), new


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("raw", type=Path, nargs="+")
    ap.add_argument("out", type=Path)
    ap.add_argument("--synthetic", type=int, default=900)
    a = ap.parse_args()
    if a.out.exists():
        shutil.rmtree(a.out)
    rng, writer, used = np.random.default_rng(0), Writer(a.out), {}
    for folder in a.raw:
        stamps = sorted({p.stem.rsplit("_", 1)[0] for p in folder.glob("1*.json")})
        held = set(stamps[2::5])
        for camera_name, found in views(folder).items():
            for k, view in enumerate(found):
                cuts, boxes = [], False
                for name in view.names:
                    label = folder / f"{name}.json"
                    if not label.exists():
                        continue
                    image, shapes = cv2.imread(str(folder / f"{name}.jpg")), json.loads(label.read_text())
                    boxes |= "box" in shapes
                    outlines = [(CLASSES.index(kind), o) for kind, found_ in shapes.items() for o in found_]
                    if not outlines:
                        continue
                    val = name.rsplit("_", 1)[0] in held
                    crops(writer, "val" if val else "train", image, outlines, camera_name, view.camera, rng, 0 if val else 4)
                    if not val and shapes["mouse"]:
                        cuts.append((image, np.array(shapes["mouse"][0], float)))
                used[f"{folder.name} {camera_name} view {k}"] = len(cuts)
                if boxes:  # the mouse lies still there, so the median picture is not an empty table
                    continue
                for split, many in (("train", 10), ("val", 0)):
                    crops(writer, split, view.empty, [], camera_name, view.camera, rng, many)
                made = 0
                while cuts and made < a.synthetic // (2 * len(found)):
                    image, outline = cuts[rng.integers(len(cuts))]
                    got = move(image, outline, view.camera, rng, view.empty)
                    if got is None:
                        continue
                    b = area(view.camera, image.shape, rng if rng.random() < 0.7 else None)
                    part = clip(got[1], b)
                    if part is not None:
                        writer.add("train", got[0][b[1]:b[3], b[0]:b[2]], [(0, part)])
                        made += 1
    (a.out / "data.yaml").write_text(f"path: {a.out.resolve()}\ntrain: images/train\nval: images/val\nnames:\n" +
                                     "".join(f"  {k}: {name}\n" for k, name in enumerate(CLASSES)))
    print(writer.n, "cut-outs", used)


if __name__ == "__main__":
    main()
