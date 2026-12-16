"""Camera <-> robot calibration with the 4 table markers (id 0-3) -> models/camera_extrinsic.json

    python linux/calibrate_extrinsic.py          # camera fixed in its final place, ./run_robot.sh running

The camera must not move afterwards (re-run this if it does). Close mujoco_control.py first:
this script reads the robot joint angles from the bridge on UDP 9870 itself.

For each marker 0..3:
  1. On the pendant stop the External Control program, then jog (Move tab) so the flange centre is
     straight above the marker centre, a few mm above the paper (tool orientation does not matter).
  2. Press that marker's number key (0-3) in the camera window: the flange x, y is recorded.
Then press  c  to compute + save. Keys: q / Esc quit.

The markers lie on the robot's mounting surface, so z = 0 is used for them (only x, y are needed).
The camera pose is solved with PnP from the 4 marker centres (image) <-> recorded robot x, y.
After saving, every visible marker shows its position in the ROBOT base frame (mm) for checking.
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
from vision_aruco import DICT, intrinsics, open_camera, show  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "models" / "camera_extrinsic.json"
REF_IDS = [0, 1, 2, 3]


class Robot:
    """Live flange position from the bridge's joint states + MuJoCo forward kinematics."""

    def __init__(self, port):
        import mujoco
        self.mujoco = mujoco
        self.m = mujoco.MjModel.from_xml_path(str(ROOT / "models" / "ur10_cb3.xml"))
        self.d = mujoco.MjData(self.m)
        self.site = self.m.site("tool0").id
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind(("0.0.0.0", port))
        except OSError:
            raise SystemExit(f"UDP {port} is busy: close mujoco_control.py / mujoco_mirror.py first")
        self.sock.setblocking(False)
        self.q, self.t, self.frozen = None, 0.0, False

    def poll(self):
        while True:
            try:
                msg = json.loads(self.sock.recv(65535))
            except BlockingIOError:
                break
            if "q" in msg:
                self.q, self.t = np.array(msg["q"]), time.time()
            elif "status" in msg:
                self.frozen = bool(msg["status"].get("frozen"))
        # frozen = driver repeats stale values (lost RTDE): recording would store the wrong pose
        return self.q is not None and time.time() - self.t < 0.5 and not self.frozen

    def flange(self):
        self.d.qpos[:6] = self.q
        self.mujoco.mj_kinematics(self.m, self.d)
        return self.d.site_xpos[self.site].copy()


def marker_centres(frame, detector):
    """Image centre (diagonal intersection, exact under perspective) of each detected marker."""
    corners, ids, _ = detector.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
    out = {}
    if ids is None:
        return out, corners, ids
    for c, mid in zip(corners, ids.flatten()):
        p = c.reshape(4, 2).astype(float)
        a, b = p[2] - p[0], p[3] - p[1]          # diagonals 0-2 and 1-3
        s = np.linalg.solve(np.array([a, -b]).T, p[1] - p[0])[0]
        out[int(mid)] = p[0] + s * a
    return out, corners, ids


def solve(points_robot, points_img, K, dist):
    """Camera pose from >= 3 (4 recommended) coplanar points. Returns T_base_cam (4x4), errors."""
    obj = np.array([[x, y, 0.0] for x, y in points_robot])
    img = np.array(points_img, float)
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_IPPE if len(obj) >= 4
                                  else cv2.SOLVEPNP_SQPNP)
    if not ok:
        raise RuntimeError("solvePnP failed")
    rvec, tvec = cv2.solvePnPRefineLM(obj, img, K, dist, rvec, tvec)
    R, _ = cv2.Rodrigues(rvec)
    T_cam_base = np.eye(4)
    T_cam_base[:3, :3], T_cam_base[:3, 3] = R, tvec.flatten()
    T_base_cam = np.linalg.inv(T_cam_base)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
    err_px = np.linalg.norm(proj.reshape(-1, 2) - img, axis=1)
    # error on the table: back-project each image point and compare with the recorded x, y
    err_mm = [np.linalg.norm(pixel_to_table(T_base_cam, K, dist, u)[:2] - np.array(p)) * 1000
              for u, p in zip(img, points_robot)]
    return T_base_cam, err_px, np.array(err_mm)


def pixel_to_table(T_base_cam, K, dist, uv, z=0.0):
    """Ray through pixel uv intersected with the plane z (robot base frame). Returns xyz."""
    n = cv2.undistortPoints(np.array([[uv]], float), K, dist).reshape(2)
    ray = T_base_cam[:3, :3] @ np.array([n[0], n[1], 1.0])
    o = T_base_cam[:3, 3]
    s = (z - o[2]) / ray[2]
    return o + s * ray


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--port", type=int, default=9870)
    args = ap.parse_args()

    robot = Robot(args.port)
    cap = open_camera(args.cam)  # FHD
    ok, frame = cap.read()
    h, w = frame.shape[:2]
    K, dist, kind = intrinsics(w, h)
    detector = cv2.aruco.ArucoDetector(DICT, cv2.aruco.DetectorParameters())
    recorded = {}  # marker id -> robot (x, y)
    T = None
    if OUT.exists():
        prev = json.loads(OUT.read_text())
        recorded = {int(k): tuple(v) for k, v in prev.get("robot_xy", {}).items()}
        T = np.array(prev["T_base_cam"])
    msg = "jog flange above a marker, press its number (0-3); c = compute"

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        live = robot.poll()
        fs = frame.shape[1] / 1280  # text sized for 1280-wide images
        lw = max(1, round(fs))
        centres, corners, ids = marker_centres(frame, detector)
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        for mid, c in centres.items():
            cv2.circle(frame, tuple(int(v) for v in c), 5, (0, 0, 255), -1)
            label = f"id {mid}"
            if mid in recorded:
                label += f" rec ({recorded[mid][0] * 1000:.0f}, {recorded[mid][1] * 1000:.0f})"
            if T is not None:
                p = pixel_to_table(T, K, dist, c)
                label += f"  cam->robot ({p[0] * 1000:.0f}, {p[1] * 1000:.0f})"
            cv2.putText(frame, label, (int(c[0]) + round(10 * fs), int(c[1]) - round(10 * fs)), cv2.FONT_HERSHEY_SIMPLEX, 0.6 * fs, (0, 255, 255), 2 * lw)
        fl = robot.flange() if live else None
        top = (f"flange mm ({fl[0] * 1000:.0f}, {fl[1] * 1000:.0f}, {fl[2] * 1000:.0f})" if live
               else "ROBOT DATA FROZEN: ./restart_robot.sh" if robot.frozen
               else "NO ROBOT DATA (./run_robot.sh running? port free?)")
        cv2.putText(frame, f"{top}   recorded {sorted(recorded)}   intrinsics {kind}", (15, round(30 * fs)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65 * fs, (0, 255, 0) if live else (0, 0, 255), 2 * lw)
        cv2.putText(frame, msg, (15, round(60 * fs)), cv2.FONT_HERSHEY_SIMPLEX, 0.65 * fs, (0, 255, 255), 2 * lw)
        show("camera <-> robot calibration", frame)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if ord("0") <= key <= ord("3"):
            mid = key - ord("0")
            if not live:
                msg = "no robot data: cannot record"
            elif fl[2] > 0.10:
                msg = f"flange is {fl[2] * 1000:.0f} mm high: go down to a few mm above the marker"
            else:
                recorded[mid] = (float(fl[0]), float(fl[1]))
                msg = f"marker {mid} recorded at ({fl[0] * 1000:.0f}, {fl[1] * 1000:.0f}) mm"
        if key == ord("c"):
            use = [mid for mid in REF_IDS if mid in recorded and mid in centres]
            if len(use) < 4:
                msg = f"need all 4 markers recorded AND visible now (have {use})"
            else:
                T, err_px, err_mm = solve([recorded[m] for m in use], [centres[m] for m in use], K, dist)
                cam = T[:3, 3]
                OUT.write_text(json.dumps({
                    "T_base_cam": np.round(T, 6).tolist(),
                    "robot_xy": {str(m): [round(v, 5) for v in recorded[m]] for m in use},
                    "image_xy": {str(m): np.round(centres[m], 2).tolist() for m in use},
                    "reproj_px": np.round(err_px, 2).tolist(), "table_err_mm": np.round(err_mm, 1).tolist(),
                    "intrinsics": kind, "date": time.strftime("%Y-%m-%d %H:%M"),
                }, indent=2))
                msg = (f"saved: table error max {err_mm.max():.1f} mm, camera at "
                       f"({cam[0] * 1000:.0f}, {cam[1] * 1000:.0f}, {cam[2] * 1000:.0f}) mm")
                print(msg, "| per marker mm:", np.round(err_mm, 1))
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
