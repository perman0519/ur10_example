"""Mirror the real UR10 in MuJoCo (runs natively on macOS).

    mjpython mac/mujoco_mirror.py            # receive joint angles over UDP from the Docker bridge
    mjpython mac/mujoco_mirror.py --demo     # no robot / no Docker: sine-wave motion

On macOS the passive viewer must be started with `mjpython` (installed with `pip install mujoco`).
Read-only: nothing is ever sent to the robot.
"""
import argparse
import json
import socket
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

MODEL = Path(__file__).resolve().parent.parent / "models" / "ur10_cb3.xml"
HOME = np.array([0.0, -np.pi / 2, 0.0, -np.pi / 2, 0.0, 0.0])


def rotvec(xmat):
    """3x3 rotation -> rotation vector (same convention as the UR pendant RX,RY,RZ)."""
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, xmat.ravel())
    w, v = quat[0], quat[1:]
    s = np.linalg.norm(v)
    if s < 1e-12:
        return np.zeros(3)
    angle = 2 * np.arctan2(s, w)
    return v / s * angle


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--demo", action="store_true", help="animate without a robot")
    ap.add_argument("--port", type=int, default=9870)
    args = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(str(MODEL))
    d = mujoco.MjData(m)
    tool = m.site("tool0").id

    sock = None
    if not args.demo:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("0.0.0.0", args.port))
        sock.setblocking(False)
        print(f"listening on udp://0.0.0.0:{args.port}  (waiting for the Docker bridge...)")

    q = HOME.copy()
    last_rx = None
    n_rx = 0
    t0 = time.time()
    last_print = 0.0

    with mujoco.viewer.launch_passive(m, d) as viewer:
        viewer.cam.lookat[:] = [-0.3, 0, 0.6]
        viewer.cam.distance = 3.0
        viewer.cam.azimuth = -60
        viewer.cam.elevation = -20

        while viewer.is_running():
            now = time.time()
            if args.demo:
                t = now - t0
                q = HOME + 0.5 * np.sin(0.3 * t * np.array([0.5, 0.4, 0.6, 0.7, 0.8, 0.9]))
            else:
                # drain the socket, keep only the newest sample
                while True:
                    try:
                        pkt, _ = sock.recvfrom(4096)
                    except BlockingIOError:
                        break
                    msg = json.loads(pkt)
                    if "q" not in msg:  # status packets are for mujoco_control.py
                        continue
                    q = np.array(msg["q"], dtype=float)
                    last_rx = now
                    n_rx += 1

            with viewer.lock():
                d.qpos[:6] = q
                mujoco.mj_forward(m, d)
            viewer.sync()

            if now - last_print > 1.0:
                pos = d.site_xpos[tool]
                rv = rotvec(d.site_xmat[tool].reshape(3, 3))
                status = "demo" if args.demo else (
                    "NO DATA" if last_rx is None or now - last_rx > 1.0 else f"{n_rx / (now - last_print):.0f} Hz")
                print(f"[{status:>8}] q(deg)={np.degrees(q).round(1).tolist()}  "
                      f"TCP mm=({pos[0]*1000:.1f}, {pos[1]*1000:.1f}, {pos[2]*1000:.1f})  "
                      f"rotvec=({rv[0]:.3f}, {rv[1]:.3f}, {rv[2]:.3f})")
                last_print = now
                n_rx = 0

            time.sleep(1 / 120)


if __name__ == "__main__":
    main()
