"""Live ArUco marker detection from a USB webcam (step 1 of the vision work).

    python linux/vision_aruco.py                 # camera 0 (the C920 here), window, q / Esc = quit
    python linux/vision_aruco.py --cam 1         # other camera (e.g. the laptop's built-in webcam)
    python linux/vision_aruco.py --snapshot out.jpg   # one frame, no window: print detections and save image

Shows every DICT_4X4_50 marker with its id, 3-D axes and distance from the camera.
Marker sizes: id 0-3 = 80 mm (table references), id 10-15 = 50 mm (objects); see tools/make_aruco_sheet.py.

Camera intrinsics: models/camera_c920.json if present (from a checkerboard calibration, next step),
otherwise a nominal C920 model (70.4 deg horizontal FOV, no distortion) -> distances good to a few %.
The user needs access to /dev/video* (member of the `video` group).
"""
import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

CALIB = Path(__file__).resolve().parent.parent / "models" / "camera_c920.json"
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
CAM_W, CAM_H = 1920, 1080  # FHD; the C920 720p mode is the same view scaled (checked), calibration scales
VIEW_W = 1280              # window width on screen (the image itself stays FHD)


def marker_size_m(mid):
    if 0 <= mid <= 3:
        return 0.080
    if 10 <= mid <= 15:
        return 0.050
    return None  # unknown id: detected, but no pose


def intrinsics(w, h):
    if CALIB.exists():
        c = json.loads(CALIB.read_text())
        K, dist = np.array(c["K"], float), np.array(c["dist"], float)
        sx, sy = w / c["width"], h / c["height"]  # calibration may be at another resolution
        K[0] *= sx
        K[1] *= sy
        return K, dist, "calibrated"
    f = (w / 2) / np.tan(np.radians(70.4 / 2))
    return np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]]), np.zeros(5), "nominal C920"


def show(name, img):
    """imshow in a resizable window that fits the laptop screen."""
    if name not in _windows:
        cv2.namedWindow(name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(name, VIEW_W, round(VIEW_W * img.shape[0] / img.shape[1]))
        _windows.add(name)
    cv2.imshow(name, img)


_windows = set()


def open_camera(idx, w=CAM_W, h=CAM_H):
    cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise SystemExit(f"camera {idx} did not open (/dev/video*? user in the video group? other app using it?)")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    for _ in range(40):  # first frames are black while the camera adjusts exposure
        ok, f = cap.read()
        if ok and f.mean() > 5:
            break
        time.sleep(0.05)
    return cap


def detect(frame, K, dist, detector):
    """Returns list of dicts: id, corners (4x2 px), and for known sizes rvec/tvec (camera frame, m)."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)
    out = []
    if ids is None:
        return out
    for c, mid in zip(corners, ids.flatten()):
        item = {"id": int(mid), "corners": c.reshape(4, 2)}
        s = marker_size_m(int(mid))
        if s is not None:
            # marker corners in its own frame (top-left, top-right, bottom-right, bottom-left), z = 0
            obj = np.array([[-s / 2, s / 2, 0], [s / 2, s / 2, 0], [s / 2, -s / 2, 0], [-s / 2, -s / 2, 0]])
            ok, rvec, tvec = cv2.solvePnP(obj, item["corners"], K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                item["rvec"], item["tvec"] = rvec.flatten(), tvec.flatten()
                item["size"] = s
        out.append(item)
    return out


def draw(frame, found, K, dist, info):
    fs = frame.shape[1] / 1280  # text sized for 1280-wide images
    lw = max(1, round(fs))
    for m in found:
        cv2.aruco.drawDetectedMarkers(frame, [m["corners"].reshape(1, 4, 2).astype(np.float32)],
                                      np.array([[m["id"]]]))
        if "tvec" in m:
            cv2.drawFrameAxes(frame, K, dist, m["rvec"], m["tvec"], m["size"] * 0.6, 2)
            x, y = m["corners"][0]
            t = m["tvec"] * 1000
            cv2.putText(frame, f"id {m['id']}  {np.linalg.norm(t):.0f} mm", (int(x), int(y) - round(12 * fs)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7 * fs, (0, 255, 255), 2 * lw)
    cv2.putText(frame, info, (15, round(30 * fs)), cv2.FONT_HERSHEY_SIMPLEX, 0.7 * fs, (0, 255, 0), 2 * lw)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--width", type=int, default=CAM_W)
    ap.add_argument("--height", type=int, default=CAM_H)
    ap.add_argument("--snapshot", help="save one annotated frame here and print detections (no window)")
    args = ap.parse_args()

    cap = open_camera(args.cam, args.width, args.height)
    ok, frame = cap.read()
    if not ok:
        raise SystemExit("no frame from camera")
    h, w = frame.shape[:2]
    K, dist, kind = intrinsics(w, h)
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(DICT, params)

    if args.snapshot:
        found = detect(frame, K, dist, detector)
        draw(frame, found, K, dist, f"{w}x{h} {kind}")
        cv2.imwrite(args.snapshot, frame)
        print(f"{w}x{h}, intrinsics: {kind}, markers: {len(found)}")
        for m in found:
            t = m.get("tvec")
            print(f"  id {m['id']}: " + (f"camera xyz mm {np.round(t * 1000).astype(int)}" if t is not None
                                        else "unknown size"))
        return

    t_prev, fps = time.time(), 0.0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        found = detect(frame, K, dist, detector)
        now = time.time()
        fps = 0.9 * fps + 0.1 / max(now - t_prev, 1e-3)
        t_prev = now
        draw(frame, found, K, dist, f"{w}x{h}  {fps:.0f} fps  intrinsics: {kind}  markers: {len(found)}")
        show("ArUco (q / Esc = quit)", frame)
        if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
            break
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
