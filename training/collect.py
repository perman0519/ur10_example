"""Save pictures of both cameras for training: one pair each time something on the table was moved and lies still.

On the Jetson:  source /opt/ros/jazzy/setup.bash; python3 training/collect.py [out/dataset/raw]
Move the object (or the arm), take the hand away, wait a second: "saved 12". Ctrl+C ends it. Observes only.
"""
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
from table import TABLE, Camera, table_area  # noqa: E402

STILL, MOVED = 3.0, 12.0  # mean grey difference of the most changed tile
PERIOD = 0.4
LIMIT = 1500


def tiles(image, area):
    x0, y0, x1, y1 = area
    return cv2.resize(cv2.cvtColor(image[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY), (40, 24), interpolation=cv2.INTER_AREA).astype(float)


def changed(a, b):
    """Largest local change, insensitive to the overall brightness."""
    d = a - b
    d -= np.median(d)
    return float(np.sort(np.abs(d).ravel())[-4:].mean())


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "out" / "dataset" / "raw"
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node, bridge, now = Node("dataset_collector"), CvBridge(), {}
    for key, topic, kind in (("c920", "/webcam/image_raw", Image), ("d435i", "/camera/camera/color/image_raw", Image),
                             ("c920_info", "/webcam/camera_info", CameraInfo),
                             ("d435i_info", "/camera/camera/color/camera_info", CameraInfo),
                             ("status", "/objects/status", String)):
        node.create_subscription(kind, topic, lambda m, k=key: now.__setitem__(k, m), 1)

    def on_tf(msg):
        for t in msg.transforms:
            if t.header.frame_id == "base" and t.child_frame_id in ("c920_optical_frame", "camera_link"):
                p, q = t.transform.translation, t.transform.rotation
                now[t.child_frame_id] = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]

    tf = node.create_subscription(TFMessage, "/tf", on_tf, 10)
    while not all(k in now for k in ("c920", "d435i", "c920_info", "d435i_info", "c920_optical_frame", "camera_link")):
        rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_subscription(tf)
    markers = [p[:2] for p in yaml.safe_load(TABLE.read_text())["fit"].values()]
    pose, info = now["c920_optical_frame"], now["c920_info"]
    area = table_area(markers, Camera(info.k, info.d, pose[:3], pose[3:]), (info.height, info.width))
    (out / "cameras.json").write_text(json.dumps({
        "c920": {"K": list(info.k), "D": list(info.d), "pose": pose},
        "d435i": {"K": list(now["d435i_info"].k), "D": list(now["d435i_info"].d), "camera_link": now["camera_link"]}}))
    count, last, saved, checked = len(list(out.glob("*_c920.jpg"))), None, None, 0.0
    print(f"ready, {count} pairs so far -> {out}", flush=True)
    while rclpy.ok() and count < LIMIT:
        rclpy.spin_once(node, timeout_sec=0.2)
        if time.monotonic() - checked < PERIOD:
            continue
        checked = time.monotonic()
        image = bridge.imgmsg_to_cv2(now["c920"], "bgr8")
        view = tiles(image, area)
        still = last is not None and changed(view, last) < STILL
        last = view
        if not still or saved is not None and changed(view, saved) < MOVED:
            continue
        saved, stamp = view, time.strftime("%m%d_%H%M%S")
        cv2.imwrite(str(out / f"{stamp}_c920.jpg"), image, [cv2.IMWRITE_JPEG_QUALITY, 96])
        cv2.imwrite(str(out / f"{stamp}_d435i.jpg"), bridge.imgmsg_to_cv2(now["d435i"], "bgr8"),
                    [cv2.IMWRITE_JPEG_QUALITY, 96])
        (out / f"{stamp}.yaml").write_text(now["status"].data if "status" in now else "")
        count += 1
        print(f"saved {count}", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
