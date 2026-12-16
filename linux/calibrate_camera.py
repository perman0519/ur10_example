"""Camera (lens) calibration with the printed ChArUco board -> models/camera_c920.json

    python linux/calibrate_camera.py                 # camera 0, 1920x1080 (FHD)
    python linux/calibrate_camera.py --square 24.8   # if your printed square is not exactly 25 mm

Window keys
  Space : capture the current view (only when enough board corners are seen)
  a     : auto-capture on/off (takes a view every second while the board is visible and moved)
  c     : calibrate with the captured views and save
  q/Esc : quit
Capture 20-30 views: board near and far, in all image corners, tilted ~30-45 deg in different directions.
Blue dots show where corners were already captured: fill the whole image, especially the corners.
Keep the camera still and focused at the working distance (C920 autofocus changes the lens model).
Afterwards vision_aruco.py picks up models/camera_c920.json automatically.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
from make_charuco_sheet import COLS, MARKER_MM, ROWS, SQUARE_MM  # noqa: E402
sys.path.insert(0, str(Path(__file__).resolve().parent))
from vision_aruco import CAM_H, CAM_W  # noqa: E402
from vision_aruco import show as show_window  # noqa: E402

OUT = Path(__file__).resolve().parent.parent / "models" / "camera_c920.json"
MIN_CORNERS = 12
MIN_VIEWS = 12


def make_board(square_mm):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
    scale = square_mm / SQUARE_MM  # marker scales with the print
    return cv2.aruco.CharucoBoard((COLS, ROWS), square_mm / 1000, MARKER_MM * scale / 1000, d)


def find(detector, frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _, _ = detector.detectBoard(gray)
    # OpenCV can return ids without matching corners (board barely visible): treat as not found
    if corners is None or ids is None or len(corners) != len(ids) or len(ids) == 0:
        return None, None, 0
    return corners, ids, len(ids)


def calibrate(board, views, size):
    """Physically constrained model (webcam): square pixels (fx = fy), no tangential distortion,
    radial k1, k2 only. A free 8-parameter fit can reach a low rms with wrong values
    (e.g. fx != fy, principal point far off) when focus changes or views are one-sided."""
    obj, img = [], []
    for corners, ids in views:
        o, i = board.matchImagePoints(corners, ids)
        if o is not None and len(o) >= 6:
            obj.append(o)
            img.append(i)
    w, h = size
    f0 = (w / 2) / np.tan(np.radians(70.4 / 2))  # nominal C920
    K0 = np.array([[f0, 0, w / 2], [0, f0, h / 2], [0, 0, 1]])
    flags = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_ASPECT_RATIO | cv2.CALIB_ZERO_TANGENT_DIST
             | cv2.CALIB_FIX_K3)
    rms, K, dist, _, _, std, _, _ = cv2.calibrateCameraExtended(obj, img, size, K0, np.zeros(5), flags=flags)
    std = std.flatten()  # fx, fy, cx, cy, k1, k2, p1, p2, k3, ...
    std[0] = max(std[0], std[1])  # with fx = fy fixed, OpenCV reports the focal uncertainty under fy
    warn = []
    if abs(K[0, 2] - w / 2) > 0.08 * w or abs(K[1, 2] - h / 2) > 0.08 * h:
        warn.append("principal point far from centre: add views with the board in every image corner")
    if std[0] > 0.01 * K[0, 0]:
        warn.append(f"focal length uncertain (+-{std[0]:.0f} px): add tilted views near and far")
    return rms, K, dist, len(obj), std, warn


def save(K, dist, size, rms, n, square, std):
    OUT.write_text(json.dumps({
        "model": "fx=fy, k1 k2 only (p1 p2 k3 fixed 0)",
        "std_fx_cx_cy_px": [round(float(std[0]), 2), round(float(std[2]), 2), round(float(std[3]), 2)],
        "camera": "Logitech C920", "width": size[0], "height": size[1],
        "K": np.round(K, 3).tolist(), "dist": np.round(dist.flatten(), 6).tolist(),
        "rms_px": round(float(rms), 3), "views": n, "square_mm": square,
        "date": time.strftime("%Y-%m-%d"),
    }, indent=2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--width", type=int, default=CAM_W)
    ap.add_argument("--height", type=int, default=CAM_H)
    ap.add_argument("--square", type=float, default=SQUARE_MM, help="measured square size of the print (mm)")
    args = ap.parse_args()

    board = make_board(args.square)
    detector = cv2.aruco.CharucoDetector(board)
    cap = cv2.VideoCapture(args.cam, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise SystemExit(f"camera {args.cam} did not open (/dev/video*? user in the video group?)")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)  # focus changes the intrinsics

    views, auto, last_auto, last_c = [], False, 0.0, None
    msg = "Space = capture, a = auto, c = calibrate"
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        size = (frame.shape[1], frame.shape[0])
        corners, ids, n = find(detector, frame)
        show = frame.copy()
        fs = frame.shape[1] / 1280  # text sized for 1280-wide images
        lw = max(1, round(fs))
        for cs, _ in views:  # coverage: where corners were already captured (fill the whole image)
            for (x, y) in cs.reshape(-1, 2)[::4]:
                cv2.circle(show, (int(x), int(y)), 2, (255, 160, 0), -1)
        if n:
            # drawn by hand: drawDetectedCornersCharuco asserts on OpenCV 5.1 python arrays
            for (x, y) in corners.reshape(-1, 2):
                cv2.circle(show, (int(x), int(y)), 4, (0, 255, 0), -1)
        good = n >= MIN_CORNERS
        now = time.time()
        take = False
        if auto and good and now - last_auto > 1.0:
            c = corners.reshape(-1, 2).mean(0)
            if last_c is None or np.linalg.norm(c - last_c) > 40:  # only when the board moved
                take, last_c = True, c
        key = cv2.waitKey(1) & 0xFF
        if key == ord(" "):
            take = good
            if not good:
                msg = f"board not seen well ({n} corners < {MIN_CORNERS})"
        if take:
            views.append((corners.copy(), ids.copy()))
            last_auto = now
            msg = f"captured view {len(views)}"
        if key == ord("a"):
            auto = not auto
            msg = "auto-capture " + ("ON: move the board slowly" if auto else "off")
        if key == ord("c"):
            if len(views) < MIN_VIEWS:
                msg = f"need {MIN_VIEWS} views, have {len(views)}"
            else:
                rms, K, dist, used, std, warn = calibrate(board, views, size)
                save(K, dist, size, rms, used, args.square, std)
                msg = (f"saved {OUT.name}: rms {rms:.2f} px, f {K[0, 0]:.0f}+-{std[0]:.1f}, "
                       f"c ({K[0, 2]:.0f}, {K[1, 2]:.0f}), {used} views")
                print(msg)
                for wmsg in warn:
                    print("  WARNING:", wmsg)
        if key in (ord("q"), 27):
            break
        cv2.putText(show, f"corners {n}  views {len(views)}  auto {'ON' if auto else 'off'}", (15, round(30 * fs)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8 * fs, (0, 255, 0) if good else (0, 0, 255), 2 * lw)
        cv2.putText(show, msg, (15, round(62 * fs)), cv2.FONT_HERSHEY_SIMPLEX, 0.7 * fs, (0, 255, 255), 2 * lw)
        show_window("camera calibration", show)
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
