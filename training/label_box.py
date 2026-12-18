"""Labels for pictures in which a box of known size was moved: box from its shape, mouse from the present model.

    python training/label_box.py out/dataset/box       # writes <picture>.json, sheet_box_*.jpg

The same box has to explain the silhouettes in both cameras. Pictures where it does not are left out.
Look at the sheets and list wrong pictures in <folder>/skip.txt.
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

sys.path.insert(0, str(Path(__file__).resolve().parent))
from box import fit, silhouette  # noqa: E402
from label import views  # noqa: E402
from table import table_area  # noqa: E402

SIZE = (0.075, 0.075, 0.105)            # m, best fit to the pictures
X, Y, TOP = (-0.66, -0.10), (-0.42, 0.40), 0.12  # m, space the box may take
GOOD, SAME = 0.80, 0.02                 # overlap with the silhouettes, m between the cameras
WEIGHTS = Path(__file__).resolve().parent.parent / "models" / "yolo" / "table-seg.pt"


def disc(radius):
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius + 1, 2 * radius + 1))


def hulls(mask):
    found = sorted(cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea, reverse=True)
    return [cv2.convexHull(c)[:, 0] for c in found if cv2.contourArea(c) > 250]


def candidates(image, view):
    """Bright things that are not in the median picture."""
    corners = np.vstack([view.camera.project([(x, y, z) for x in X for y in Y]) for z in (0, TOP)])
    space = cv2.fillPoly(np.zeros(image.shape[:2], np.uint8), [cv2.convexHull(np.int32(corners))], 1) > 0
    blur = lambda i: cv2.GaussianBlur(i, (3, 3), 0).astype(float)
    mask = ((np.abs(blur(image) - blur(view.empty)).max(2) > 28) & (image.min(2) > 95) & space).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, disc(1))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, disc(6))
    return hulls(cv2.morphologyEx(mask, cv2.MORPH_OPEN, disc(5)))[:4]


def refine(image, shape):
    """GrabCut around the place where the box should be."""
    x, y, w, h = cv2.boundingRect(np.int32(shape))
    pad, near = int(max(w, h) * 0.45), max(2, int(min(w, h) * 0.14))
    x0, y0 = max(0, x - pad), max(0, y - pad)
    part = image[y0:min(image.shape[0], y + h + pad), x0:min(image.shape[1], x + w + pad)]
    inside = cv2.fillPoly(np.zeros(part.shape[:2], np.uint8), [np.int32(shape) - [x0, y0]], 1)
    labels = np.full(inside.shape, cv2.GC_BGD, np.uint8)
    labels[cv2.dilate(inside, disc(near)) > 0] = cv2.GC_PR_BGD
    labels[inside > 0] = cv2.GC_PR_FGD
    labels[cv2.erode(inside, disc(int(near * 1.6)), borderValue=0) > 0] = cv2.GC_FGD
    cv2.setRNGSeed(1)
    cv2.grabCut(cv2.cvtColor(part, cv2.COLOR_BGR2LAB), labels, None, np.zeros((1, 65)), np.zeros((1, 65)), 5,
                cv2.GC_INIT_WITH_MASK)
    mask = np.uint8((labels == cv2.GC_FGD) | (labels == cv2.GC_PR_FGD))
    mask = cv2.morphologyEx(cv2.morphologyEx(mask, cv2.MORPH_OPEN, disc(2)), cv2.MORPH_CLOSE, disc(4))
    found = hulls(mask)
    return found[0] + [x0, y0] if found else np.int32(shape)


def locate(pictures):
    """pictures: [(image, view)] of both cameras. Returns pose, overlaps and the distance between the cameras."""
    first, second = ([(v.camera, o) for o in candidates(i, v)] for i, v in pictures)
    tries = [fit([a, b], SIZE) for a in first for b in second]
    if not tries:
        return None
    pose = max(tries, key=lambda t: min(t[1]))[0]
    for _ in range(3):
        seen = [(v.camera, refine(i, silhouette(v.camera, pose, SIZE))) for i, v in pictures]
        pose, scores = fit(seen, SIZE)
    alone = [np.array(fit([s], SIZE)[0][:2]) for s in seen]
    return pose, scores, np.linalg.norm(alone[0] - alone[1])


def mouse(model, image, view, names):
    x0, y0, x1, y1 = table_area(names, view.camera, image.shape)
    result = model(image[y0:y1, x0:x1], imgsz=640, conf=0.5, verbose=False)[0]
    if result.masks is None:
        return []
    best = int(result.boxes.conf.argmax())
    return [(cv2.convexHull(np.float32(result.masks.xy[best]))[:, 0] + [x0, y0]).tolist()]


def main():
    from label import fit_markers
    folder, model = Path(sys.argv[1]), YOLO(WEIGHTS)
    markers = [m[:2] for m in fit_markers().values()]
    skip = folder / "skip.txt"
    skip = set(skip.read_text().split()) if skip.exists() else set()
    for old in list(folder.glob("sheet_*")) + list(folder.glob("1*.json")):
        old.unlink()
    known, rows, used = views(folder), [], 0
    for stamp in sorted({p.stem.rsplit("_", 1)[0] for p in folder.glob("*_c920.jpg")}):
        names = [f"{stamp}_{c}" for c in ("c920", "d435i")]
        pictures = [(cv2.imread(str(folder / f"{n}.jpg")),
                     next((v for v in known[c] if n in v.names), known[c][0])) for n, c in zip(names, ("c920", "d435i"))]
        found = locate(pictures)
        good = found is not None and min(found[1]) > GOOD and found[2] < SAME and stamp not in skip
        used += good
        print(stamp, "left out" if not good else "ok", *([] if found is None else
              [np.round(found[0], 3), np.round(found[1], 2), f"{found[2] * 1000:.0f} mm"]))
        for name, (image, view) in zip(names, pictures):
            shapes = {"box": [silhouette(view.camera, found[0], SIZE).tolist()] if good else [],
                      "mouse": mouse(model, image, view, markers)}
            if good:
                (folder / f"{name}.json").write_text(json.dumps(shapes))
            for kind, color in (("box", (0, 0, 255)), ("mouse", (0, 255, 0))):
                for shape in shapes[kind]:
                    cv2.polylines(image, [np.int32(shape)], True, color, 2)
            x0, y0, x1, y1 = table_area(markers, view.camera, image.shape)
            show = cv2.resize(image[max(0, y0 - 40):y1, x0:x1], (330, 220))
            cv2.putText(show, f"{stamp[5:]} {'ok' if good else 'left out'}", (4, 14), 0, 0.45, (0, 0, 255), 1)
            rows.append(show)
    for k in range(0, len(rows), 36):
        part = rows[k:k + 36] + [np.zeros_like(rows[0])] * (-len(rows[k:k + 36]) % 6)
        cv2.imwrite(str(folder / f"sheet_box_{k // 36}.jpg"), np.vstack([np.hstack(part[i:i + 6]) for i in range(0, len(part), 6)]))
    print(f"{used} positions labelled")


if __name__ == "__main__":
    main()
