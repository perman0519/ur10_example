"""Outline the moved object in the collected pictures -> YOLO segmentation labels + contact sheets to check by eye.

    python training/label.py out/dataset/raw       # writes <picture>.json, views.json, sheet_*.png

The cameras stand still while the object moves, so the median of many pictures is the empty table and the object is
what differs from it. Pictures are grouped by the position of the table markers first: a camera that was bumped gets
a new view with its own pose and its own empty table.
Look at the sheets and list wrong pictures in <folder>/skip.txt (one name per line, e.g. 1216_132740_d435i).
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "ros"))
from object_classifier import TABLE, Camera, Webcam  # noqa: E402

HEIGHT = 0.013            # m, plane through the middle of the object
SAME_VIEW = 4.0           # px, marker shift that still counts as the same camera position
MIN_PICTURES = 8          # for a usable empty table
SIZE = (60, 150)          # mm, longer side of the visible part
AREA = 2000               # mm2
TABLE_X, TABLE_Y = (-0.64, -0.10), (-0.42, 0.36)  # m, where objects may lie (front edge of the table to the robot)
# camera_link -> colour frame of this D435i (from /tf_static)
LINK_TO_COLOR = ((-0.00039, 0.01491, 0.00003), (-0.00246, 0.00021, 0.00591, 0.99998))
DETECTOR = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))


def fit_markers():
    return {int(k): v for k, v in yaml.safe_load(TABLE.read_text())["fit"].items()}


def stored_camera(info, name):
    """Pose the calibration had when the collection started."""
    c = info[name]
    if name == "c920":
        return Camera(c["K"], c["D"], c["pose"][:3], c["pose"][3:])
    link, camera = np.array(c["camera_link"]), Camera(c["K"], c["D"], (0, 0, 0), (0, 0, 0, 1))
    turn = lambda q: Camera(np.eye(3), np.zeros(5), (0, 0, 0), q).R
    camera.R = turn(link[3:]) @ turn(LINK_TO_COLOR[1]) @ turn((-0.5, 0.5, -0.5, 0.5))
    camera.t = link[:3] + turn(link[3:]) @ np.array(LINK_TO_COLOR[0])
    return camera


def marker_centres(image):
    corners, ids, _ = DETECTOR.detectMarkers(image)
    out = {}
    for c, i in zip(corners, [] if ids is None else ids.ravel()):
        a, b, c2, d = c[0]
        s = np.linalg.solve(np.array([c2 - a, b - d]).T, b - a)
        out[int(i)] = a + s[0] * (c2 - a)
    return out


def solve(centres, K, D):
    """Camera pose from the four table markers."""
    fit = fit_markers()
    world, pixels = np.array([fit[i] for i in fit], float), np.array([centres[i] for i in fit], float)
    _, rvec, tvec = cv2.solvePnP(world, pixels, K, D, flags=cv2.SOLVEPNP_IPPE)
    rvec, tvec = cv2.solvePnPRefineLM(world, pixels, K, D, rvec, tvec)
    camera = Camera(K, D, (0, 0, 0), (0, 0, 0, 1))
    camera.R = cv2.Rodrigues(rvec)[0].T
    camera.t = (-camera.R @ tvec).ravel()
    return camera


class View:
    """One position of one camera."""

    def __init__(self, first):
        self.centres, self.names = {i: [c] for i, c in first.items()}, []

    def matches(self, centres):
        shared = [i for i in centres if i in self.centres]
        return len(shared) >= 2 and max(np.linalg.norm(centres[i] - np.median(self.centres[i], 0)) for i in shared) < SAME_VIEW

    def add(self, name, centres):
        self.names.append(name)
        for i, c in centres.items():
            self.centres.setdefault(i, []).append(c)

    def finish(self, folder, info, name):
        self.camera = stored_camera(info, name)
        centres = {i: np.median(c, 0) for i, c in self.centres.items()}
        if set(fit_markers()) <= set(centres):
            self.camera = solve(centres, self.camera.K, self.camera.D)
        ids = [i for i in fit_markers() if i in centres]
        error = np.linalg.norm(self.camera.project([fit_markers()[i] for i in ids]) - [centres[i] for i in ids], axis=1)
        self.ok = len(ids) >= 3 and error.max() < 12
        print(f"{name}: view with {len(self.names)} pictures, markers {sorted(centres)}, off by up to {error.max():.1f} px")
        self.empty = np.median([cv2.imread(str(folder / f"{n}.jpg")) for n in self.names], axis=0).astype(np.uint8)
        fit = np.array([p[:2] for p in fit_markers().values()])
        corners = np.vstack([self.camera.project([(x, y, z) for x in TABLE_X for y in TABLE_Y]) for z in (0, 0.03)])
        self.table = cv2.fillPoly(np.zeros(self.empty.shape[:2], np.uint8), [cv2.convexHull(np.int32(corners))], 1) > 0
        x0, y0, x1, y1 = Webcam(fit).table_area(self.camera, self.empty.shape)
        self.area = tuple(map(int, (x0, y0, x1, y1)))


def views(folder):
    """{"c920": [View], "d435i": [View]}, only those with enough pictures for an empty table."""
    info, out = json.loads((folder / "cameras.json").read_text()), {}
    for camera in ("c920", "d435i"):
        found = []
        for path in sorted(folder.glob(f"*_{camera}.jpg")):
            centres = marker_centres(cv2.imread(str(path)))
            view = next((v for v in found if v.matches(centres)), None)
            if view is None:
                if len(centres) < 2:
                    continue
                view = View(centres)
                found.append(view)
            view.add(path.stem, centres)
        found = [v for v in found if len(v.names) >= MIN_PICTURES]
        for v in found:
            v.finish(folder, info, camera)
        out[camera] = [v for v in found if v.ok]
    return out


def outline(image, view):
    """Convex outline (pixels) of what lies on the table, or None."""
    gain = np.median(image[view.table].astype(float)) / max(1.0, np.median(view.empty[view.table].astype(float)))
    empty = np.clip(view.empty * gain, 0, 255)
    change = np.abs(image.astype(float) - empty).max(2)
    darker = empty.max(2) - image.max(2)
    mask = (((darker > 40) & (image.max(2) < 130)) | (change > 70)) & view.table
    disc = lambda r: cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
    mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_OPEN, disc(2))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, disc(6))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, disc(5))
    best = None
    for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
        hull = cv2.convexHull(c)[:, 0]
        flat = np.float32(view.camera.on_plane(hull, HEIGHT) * 1000)
        longest, area = max(cv2.minAreaRect(flat)[1]), cv2.contourArea(flat)
        solid = cv2.contourArea(c) / max(1.0, cv2.contourArea(hull))
        if SIZE[0] < longest < SIZE[1] and area > AREA and solid > 0.85 and (best is None or area > best[0]):
            best = area, hull
    return None if best is None else best[1]


def main():
    folder = Path(sys.argv[1])
    skip = folder / "skip.txt"
    skip = set(skip.read_text().split()) if skip.exists() else set()
    rows, summary = [], {}
    for old in list(folder.glob("sheet_*")) + list(folder.glob("1*.json")):
        old.unlink()
    for camera, found in views(folder).items():
        for k, view in enumerate(found):
            for name in view.names:
                image = cv2.imread(str(folder / f"{name}.jpg"))
                shape = None if name in skip else outline(image, view)
                kind = "skipped" if name in skip else "mouse" if shape is not None else "none"
                summary[camera, k, kind] = summary.get((camera, k, kind), 0) + 1
                if name not in skip:
                    (folder / f"{name}.json").write_text(json.dumps({"mouse": [] if shape is None else [shape.tolist()]}))
                if shape is not None:
                    cv2.polylines(image, [np.int32(shape)], True, (0, 255, 0), 2)
                x0, y0, x1, y1 = view.area
                x0, y0, x1, y1 = max(0, x0 - 50), max(0, y0 - 30), x1 + 40, y1 + 40
                show = cv2.resize(image[y0:y1, x0:x1], (400, 226))
                cv2.putText(show, f"{name[5:]} v{k} {kind}", (5, 16), 0, 0.5, (0, 255, 255) if shape is not None else (90, 90, 255), 1)
                rows.append(show)
    for k in range(0, len(rows), 30):
        part = rows[k:k + 30] + [np.zeros_like(rows[0])] * (-len(rows[k:k + 30]) % 5)
        cv2.imwrite(str(folder / f"sheet_{k // 30:02d}.png"), np.vstack([np.hstack(part[i:i + 5]) for i in range(0, len(part), 5)]))
    print(summary)


if __name__ == "__main__":
    main()
