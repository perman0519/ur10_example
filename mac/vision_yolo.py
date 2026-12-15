"""Object detection with YOLO (segmentation) -> object pose in the ROBOT base frame -> UDP to MuJoCo.

    python mac/vision_yolo.py                          # the 27 table-top classes in CLASSES
    python mac/vision_yolo.py --classes "cup,bottle"   # only these (any of the 80 COCO names)
    python mac/vision_yolo.py --classes all            # all 80 COCO classes
    python mac/vision_yolo.py --d435i                  # D435i on the Jetson instead of the Mac webcam

Needs models/camera_c920.json (lens) and models/camera_extrinsic.json (camera <-> robot) from
calibrate_camera.py / calibrate_extrinsic.py, with the camera still in the same place.

How the pose is found: the object's segmentation mask outline is projected from the image onto the plane
z = --height (top of the object; the table is z = 0), then a minimum-area rectangle around those points
gives centre x, y, size and yaw in the robot frame. A webcam has no depth, so this assumes the object
lies on the table and its height is known: HEIGHTS has a typical height per class (--height overrides).
With --d435i the height is measured from the aligned depth, the outline is projected onto the plane at half
that height, and the camera pose is the live /tf of ur10_vision (no camera_c920 / camera_extrinsic pose).

Sends every frame to UDP 127.0.0.1:9872:
  {"t": time, "objects": [{"name", "conf", "x", "y", "z", "yaw", "length", "width"}, ...]}   (m, rad)
mujoco_control.py --vision shows them and can send the robot above the best one.
"""
import argparse
import json
import socket
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from calibrate_extrinsic import pixel_to_table  # noqa: E402
from d435i_stream import D435i, surface_points  # noqa: E402
from vision_aruco import intrinsics, open_camera, show  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
MODEL = ROOT / "models" / "yolo" / "yolo11s-seg.pt"
EXTRINSIC = ROOT / "models" / "camera_extrinsic.json"
TABLE_MARGIN = 0.15  # m around the 4 reference markers that still counts as "on the table"


# table-top COCO classes (the default) and their typical height (m) = z of the top surface.
# mujoco_control.py shows each one with its 3-D model (tools/fetch_object_assets.py).
HEIGHTS = {
    "cell phone": 0.010, "mouse": 0.040, "remote": 0.020, "keyboard": 0.030, "book": 0.040,
    "scissors": 0.015, "clock": 0.120, "laptop": 0.020,
    "cup": 0.100, "bottle": 0.200, "wine glass": 0.200, "bowl": 0.060, "fork": 0.020, "knife": 0.020,
    "spoon": 0.020, "vase": 0.250,
    "apple": 0.080, "orange": 0.080, "banana": 0.040, "carrot": 0.030, "broccoli": 0.120, "donut": 0.040,
    "sandwich": 0.050, "cake": 0.080,
    "sports ball": 0.070, "teddy bear": 0.250, "toothbrush": 0.030,
}
CLASSES = list(HEIGHTS)
DEFAULT_HEIGHT = 0.050  # classes not in HEIGHTS (with --classes all)


def load_extrinsic():
    if not EXTRINSIC.exists():
        raise SystemExit("models/camera_extrinsic.json missing: run mac/calibrate_extrinsic.py first")
    c = json.loads(EXTRINSIC.read_text())
    xy = np.array(list(c["robot_xy"].values()))
    box = (xy.min(0) - TABLE_MARGIN, xy.max(0) + TABLE_MARGIN)
    return np.array(c["T_base_cam"]), box


def object_pose(poly_px, T, K, dist, height):
    """Mask outline (image px) -> rectangle on the plane z = height in the robot frame."""
    pts = np.array([pixel_to_table(T, K, dist, p, z=height)[:2] for p in poly_px])
    (cx, cy), (a, b), ang = cv2.minAreaRect((pts * 1000).astype(np.float32))  # in mm
    yaw = np.radians(ang) if a >= b else np.radians(ang + 90)  # yaw of the LONG side
    yaw = (yaw + np.pi / 2) % np.pi - np.pi / 2  # rectangle is symmetric: keep (-90, 90] deg
    return cx / 1000, cy / 1000, yaw, max(a, b) / 1000, min(a, b) / 1000


def project(T, K, dist, xyz):
    """Robot-frame points -> image px (for drawing the found rectangle back on the image)."""
    T_cam = np.linalg.inv(T)
    rvec, _ = cv2.Rodrigues(T_cam[:3, :3])
    px, _ = cv2.projectPoints(np.asarray(xyz, float), rvec, T_cam[:3, 3], K, dist)
    return px.reshape(-1, 2)


def measured_height(f, poly):
    """Top of the object above the table (m) from the D435i depth inside the mask, None = not enough depth."""
    mask = np.zeros(f["depth"].shape, np.uint8)
    cv2.fillPoly(mask, [poly.astype(np.int32)], 1)
    pts = surface_points(f, cv2.erode(mask, np.ones((3, 3), np.uint8)))
    if len(pts) < max(30, 0.3 * mask.sum()):
        return None
    return max(float(np.percentile(pts[:, 2], 95)), 0.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--d435i", nargs="?", const="ws://127.0.0.1:8765", metavar="URL",
                    help="use the Jetson D435i through foxglove_bridge (default URL: %(const)s)")
    ap.add_argument("--classes", default=",".join(CLASSES),
                    help='comma separated COCO names, or "all" (default: the 27 table-top classes)')
    ap.add_argument("--height", type=float, default=None,
                    help="object height = top surface z (m) for every class (default: per class, HEIGHTS)")
    ap.add_argument("--conf", type=float, default=0.35)
    ap.add_argument("--imgsz", type=int, default=None,
                    help="YOLO input size (bigger = small objects, slower; default 1280, --d435i 864)")
    ap.add_argument("--send", default="127.0.0.1:9872")
    args = ap.parse_args()
    if args.imgsz is None:
        args.imgsz = 864 if args.d435i else 1280

    from ultralytics import YOLO  # slow import, after argument errors
    model = YOLO(str(MODEL))
    names = model.names
    want = None if args.classes == "all" else {s.strip() for s in args.classes.split(",")}
    if want and not want <= set(names.values()):
        raise SystemExit(f"unknown class {sorted(want - set(names.values()))}; COCO names: "
                         + ", ".join(sorted(names.values())))
    T, (lo, hi) = load_extrinsic()
    host, port = args.send.split(":")
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    if args.d435i:
        stream, stamp, why_shown = D435i(args.d435i), None, None
        source = f"D435i {args.d435i}"
    else:
        cap = open_camera(args.cam)
        ok, frame = cap.read()
        h, w = frame.shape[:2]
        K, dist, kind = intrinsics(w, h)
        source = f"camera {w}x{h} ({kind})"
    label = "all" if want is None else (f"{len(want)} classes" if len(want) > 3 else args.classes)
    print(f"{source}, classes: {label}, sending to {args.send}  (q / Esc = quit)")
    t_prev, fps = time.time(), 0.0
    while True:
        if args.d435i:
            f, why = stream.read(stamp)
            if why != why_shown:
                print("D435i: " + (why or "live"), flush=True)
                why_shown = why
            if f is None:
                tx.sendto(json.dumps({"t": time.time(), "objects": []}).encode(), (host, int(port)))
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    break
                continue
            stamp, frame, T, K, dist = f["stamp"], f["bgr"], f["T"], f["K"], f["D"]
        else:
            ok, frame = cap.read()
            if not ok:
                break
        w = frame.shape[1]
        r = model.predict(frame, device="mps", imgsz=args.imgsz, conf=args.conf, retina_masks=True,
                          verbose=False)[0]
        objects = []
        fs = w / 1280
        if r.masks is not None:
            for poly, cls, conf in zip(r.masks.xy, r.boxes.cls.cpu().numpy(), r.boxes.conf.cpu().numpy()):
                name = names[int(cls)]
                if (want and name not in want) or len(poly) < 3:
                    continue
                if args.height is not None:
                    z = args.height
                elif args.d435i:
                    z = measured_height(f, poly)
                    if z is None:
                        continue
                else:
                    z = HEIGHTS.get(name, DEFAULT_HEIGHT)
                plane = z / 2 if args.d435i else z
                x, y, yaw, length, width = object_pose(poly, T, K, dist, plane)
                on_table = lo[0] <= x <= hi[0] and lo[1] <= y <= hi[1]
                color = (0, 255, 0) if on_table else (0, 140, 255)
                cv2.polylines(frame, [poly.astype(np.int32)], True, color, max(1, round(2 * fs)))
                # the rectangle found in robot coordinates, drawn back into the image
                c, s = np.cos(yaw), np.sin(yaw)
                corners = [(x + c * dl - s * dw, y + s * dl + c * dw, plane)
                           for dl, dw in ((length / 2, width / 2), (-length / 2, width / 2),
                                          (-length / 2, -width / 2), (length / 2, -width / 2))]
                cv2.polylines(frame, [project(T, K, dist, corners).astype(np.int32)], True, (255, 0, 255),
                              max(1, round(2 * fs)))
                u, v = poly.mean(0)
                label = (f"{name} {conf:.2f}  ({x * 1000:.0f}, {y * 1000:.0f}) mm  {np.degrees(yaw):.0f} deg"
                         + ("" if on_table else "  OFF TABLE"))
                cv2.putText(frame, label, (int(u) - 60, int(v) - round(25 * fs)), cv2.FONT_HERSHEY_SIMPLEX,
                            0.6 * fs, color, max(1, round(2 * fs)))
                if on_table:
                    objects.append({"name": name, "conf": round(float(conf), 3), "x": round(x, 4),
                                    "y": round(y, 4), "z": round(z, 4), "yaw": round(float(yaw), 4),
                                    "length": round(length, 4), "width": round(width, 4)})
        tx.sendto(json.dumps({"t": time.time(), "objects": objects}).encode(), (host, int(port)))
        now = time.time()
        fps = 0.9 * fps + 0.1 / max(now - t_prev, 1e-3)
        t_prev = now
        cv2.putText(frame, f"YOLO {label}  {fps:.0f} fps  on table: {len(objects)}  -> udp {args.send}",
                    (15, round(30 * fs)), cv2.FONT_HERSHEY_SIMPLEX, 0.7 * fs, (0, 255, 0), max(1, round(2 * fs)))
        show("YOLO objects (q / Esc = quit)", frame)
        if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
            break
    if not args.d435i:
        cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
