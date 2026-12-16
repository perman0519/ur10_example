"""YOLO on both cameras: /objects/status, D435i and C920 colour -> /objects/labels

D435i: a crop around each object found by object_localization_node (depth) says what it is, so a depth glitch on the
bare table does not become a "mouse".
Both cameras: the table area is searched on its own, whatever the depth says. The outline gives position, size and
yaw on the table, so one camera that sees the object well is enough. The height comes from the depth (or the last one
measured for that class).
Runs on the Jetson in .venv-fusion (torch + ultralytics), see run_vision.sh. Observes only.

/objects/labels (std_msgs/String, JSON):
    {"stamp": s,
     "objects": [{"id": 79, "name": "mouse" or null, "conf": 0.9, "looks": 5}],
     "webcam": [{"id": 1001, "camera": "C920" or "D435i", "match": 79 or null, "name": "mouse", "conf": 0.88, "x", "y", "z" (top), "yaw",
                 "length", "width": metres / rad in the robot base frame, "outline": [[u, v], ...] pixels of that camera}]}
    name is null until MIN_LOOKS agree, and for objects that are no known class.
"""
import argparse
import json
import time
from collections import OrderedDict
from pathlib import Path

import cv2
import numpy as np
import yaml

WEIGHTS = Path(__file__).resolve().parent.parent / "models" / "yolo"
MODELS = WEIGHTS / "table-seg.pt", WEIGHTS / "yolo11s-seg.pt"  # trained on this table (training/), else COCO
CROP = 320       # px, network input
CONTEXT = 2.5    # crop side / longer side of the object
MIN_CONF = 0.25  # weakest detection that counts as a look
MIN_IOU = 0.4    # detection box vs. object box
MIN_LOOKS = 2
ACCEPT = 0.5     # smoothed confidence needed for a name
GAIN = 0.4       # weight of a new look
KNOWN_PERIOD, NEW_PERIOD = 2.0, 0.3  # s between looks at a named / unnamed object
FORGET_S = 3.0

TABLE = Path(__file__).resolve().parent.parent / "ros2_ws/src/ur10_vision/config/table_markers.yaml"
WEBCAM_PERIOD = 0.4    # s between searches of one camera, they take turns
WEBCAM_CONF = 0.5      # for a new object
WEBCAM_KEEP = 0.2      # where the same object was a moment ago
WEBCAM_CONFIRM = 3     # searches in a row
WEBCAM_IMAGE = 640
MARGIN = 0.05          # m around the marker rectangle
HEIGHTS = {"mouse": 0.028, "cup": 0.09, "bottle": 0.20, "cell phone": 0.010, "remote": 0.02, "keyboard": 0.02,
           "book": 0.02, "scissors": 0.012}  # until the depth has measured one
DEFAULT_HEIGHT = 0.03
LENGTHS = {"mouse": (0.06, 0.14)}  # m, plausible longer side; anything else is a false detection
SAME_OBJECT = 0.05     # m between the two cameras' centres


def crop(image, box):
    """Square crop around box (x, y, w, h) scaled to CROP; returns it and the box inside it (x0, y0, x1, y1)."""
    x, y, w, h = box
    scale = CROP / (max(w, h) * CONTEXT)
    cx, cy = x + w / 2, y + h / 2
    M = np.float32([[scale, 0, CROP / 2 - cx * scale], [0, scale, CROP / 2 - cy * scale]])
    out = cv2.warpAffine(image, M, (CROP, CROP), flags=cv2.INTER_LINEAR, borderValue=(114, 114, 114))
    half = np.array([w, h]) * scale / 2
    return out, np.r_[CROP / 2 - half, CROP / 2 + half]


def iou(a, b):
    w, h = np.minimum(a[2:], b[2:]) - np.maximum(a[:2], b[:2])
    if w <= 0 or h <= 0:
        return 0.0
    area = lambda r: (r[2] - r[0]) * (r[3] - r[1])
    return float(w * h / (area(a) + area(b) - w * h))


def best_name(detections, box):
    """detections: [(name, conf, (x0, y0, x1, y1))] -> (name, conf) of the one on the object, or (None, 0)."""
    hits = [(conf, name) for name, conf, r in detections if conf >= MIN_CONF and iou(np.asarray(r, float), box) >= MIN_IOU]
    return max(hits)[::-1] if hits else (None, 0.0)


class Labels:
    """Smoothed class confidence per object id."""

    def __init__(self):
        self.tracks = {}

    def due(self, ident, now):
        t = self.tracks.get(ident)
        return t is None or now - t["looked"] >= (KNOWN_PERIOD if self.name(ident)[0] else NEW_PERIOD)

    def look(self, ident, name, conf, now):
        t = self.tracks.setdefault(ident, {"scores": {}, "looks": 0, "looked": now, "seen": now})
        gain = 1.0 if t["looks"] == 0 else GAIN
        for n in set(t["scores"]) | ({name} if name else set()):
            old = t["scores"].get(n, 0.0)
            t["scores"][n] = old + gain * ((conf if n == name else 0.0) - old)
        t["looks"] += 1
        t["looked"] = now

    def keep(self, idents, now):
        for i in idents:
            if i in self.tracks:
                self.tracks[i]["seen"] = now
        self.tracks = {i: t for i, t in self.tracks.items() if now - t["seen"] < FORGET_S}

    def name(self, ident):
        t = self.tracks.get(ident)
        if not t or t["looks"] < MIN_LOOKS or not t["scores"]:
            return None, 0.0
        name = max(t["scores"], key=t["scores"].get)
        conf = t["scores"][name]
        return (name, conf) if conf >= ACCEPT else (None, conf)


class Camera:
    def __init__(self, K, D, position, quaternion):
        x, y, z, w = quaternion
        self.K, self.D, self.t = np.asarray(K, float).reshape(3, 3), np.asarray(D, float), np.asarray(position, float)
        self.R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                           [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                           [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

    def project(self, points):
        rvec = cv2.Rodrigues(self.R.T)[0]
        return cv2.projectPoints(np.float64(points).reshape(-1, 1, 3), rvec, -self.R.T @ self.t, self.K, self.D)[0][:, 0]

    def on_plane(self, pixels, z):
        """Base x, y where the rays through the pixels meet the plane at height z."""
        rays = cv2.undistortPoints(np.float64(pixels).reshape(-1, 1, 2), self.K, self.D)[:, 0]
        rays = np.c_[rays, np.ones(len(rays))] @ self.R.T
        return (self.t + rays * ((z - self.t[2]) / rays[:, 2])[:, None])[:, :2]


def footprint(camera, outline, height):
    """(x, y, yaw, length, width) of an object of this height: the outline also shows its sides, so only the area
    covered both near the table and near the top belongs to it."""
    low, high = (cv2.convexHull(np.float32(camera.on_plane(outline, height * f) * 1000)) for f in (0.1, 0.9))
    area, common = cv2.intersectConvexConvex(low, high)
    if area < 100 or common is None:
        return None
    (x, y), (w, h), angle = cv2.minAreaRect(common)
    yaw = np.radians(angle if w >= h else angle + 90)
    yaw = (yaw + np.pi / 2) % np.pi - np.pi / 2
    return x / 1000, y / 1000, float(yaw), max(w, h) / 1000, min(w, h) / 1000


class Webcam:
    """Objects found in the whole picture of one camera, followed from search to search."""

    def __init__(self, markers, name="C920", first=1001):
        self.name = name
        self.markers = np.asarray(markers, float)  # (n, 2)
        self.hull = cv2.convexHull(np.float32(self.markers))
        self.heights, self.tracks, self.next = dict(HEIGHTS), {}, first

    def table_area(self, camera, shape):
        """Pixel rectangle x0, y0, x1, y1 around the table area, up to 8 cm above it."""
        middle = self.markers.mean(0)
        wide = middle + (self.markers - middle) * 1.12
        pixels = np.vstack([camera.project(np.c_[wide, np.full(len(wide), z)]) for z in (0, 0.08)])
        x0, y0 = np.clip(pixels.min(0), 0, [shape[1] - 1, shape[0] - 1]).astype(int)
        x1, y1 = np.clip(pixels.max(0), 1, [shape[1], shape[0]]).astype(int)
        return x0, y0, x1, y1

    def update(self, camera, found, objects, now):
        """found: [(name, conf, outline pixels)], objects: depth objects [{"id", "x", "y", "height"}]"""
        tracks, used = {}, set()
        for name, conf, outline in sorted(found, key=lambda f: -f[1]):
            height = self.heights.get(name, DEFAULT_HEIGHT)
            pose = footprint(camera, outline, height)
            if pose is None:
                continue
            near = [o for o in objects if np.hypot(o["x"] - pose[0], o["y"] - pose[1]) < SAME_OBJECT]
            match = min(near, key=lambda o: np.hypot(o["x"] - pose[0], o["y"] - pose[1])) if near else None
            if match:
                pose, height = footprint(camera, outline, match["height"]) or pose, match["height"]
                self.heights[name] = height
            x, y, yaw, length, width = pose
            shortest, longest = LENGTHS.get(name, (0.0, 1.0))
            if not shortest <= length <= longest or cv2.pointPolygonTest(self.hull, (float(x), float(y)), True) < -MARGIN:
                continue
            old = [i for i, t in self.tracks.items() if i not in used and t["name"] == name
                   and np.hypot(t["x"] - x, t["y"] - y) < SAME_OBJECT]
            if old:
                ident = min(old, key=lambda i: np.hypot(self.tracks[i]["x"] - x, self.tracks[i]["y"] - y))
                t = self.tracks[ident]
                hits = t["hits"] + 1
                if np.hypot(t["x"] - x, t["y"] - y) < 0.008:  # at rest: smooth
                    x, y = t["x"] + 0.3 * (x - t["x"]), t["y"] + 0.3 * (y - t["y"])
                    length, width = t["length"] + 0.3 * (length - t["length"]), t["width"] + 0.3 * (width - t["width"])
                    turn = (yaw - t["yaw"] + np.pi / 2) % np.pi - np.pi / 2
                    yaw = (t["yaw"] + 0.3 * turn + np.pi / 2) % np.pi - np.pi / 2
            elif conf < WEBCAM_CONF:
                continue
            else:
                ident, hits, self.next = self.next, 1, self.next + 1
            used.add(ident)
            tracks[ident] = {"id": ident, "camera": self.name, "match": match["id"] if match else None, "name": name, "conf": conf, "x": x,
                             "y": y, "z": height, "yaw": yaw, "length": length, "width": width, "hits": hits,
                             "seen": now, "outline": cv2.approxPolyDP(np.int32(outline), 1.5, True)[:, 0].tolist()}
        for i, t in self.tracks.items():  # one missed search does not end a track
            if i not in tracks and now - t["seen"] < 2.5 * WEBCAM_PERIOD:
                tracks[i] = t
        self.tracks = tracks

    def confirmed(self):
        return [{k: round(v, 4) if isinstance(v, float) else v for k, v in t.items() if k not in ("hits", "seen")}
                for t in self.tracks.values() if t["hits"] >= WEBCAM_CONFIRM]


def parse_status(text):
    """/objects/status YAML -> (image stamp ns, [{"id", "box" (x, y, w, h) px, "x", "y", "height" m}])"""
    data = yaml.safe_load(text)
    if "stamp_ns" not in data:
        return None, []
    out = []
    for o in data["objects"] or []:
        x, y, _ = (float(v) / 1000 for v in o["xyz_mm"].split())
        out.append({"id": o["id"], "box": tuple(map(int, o["box_px"].split())), "x": x, "y": y,
                    "height": float(o["size_mm"].split()[2]) / 1000})
    return data["stamp_ns"], out


def main():
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Bool, String
    from tf2_msgs.msg import TFMessage
    from ultralytics import YOLO

    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=str(next((m for m in MODELS if m.exists()), MODELS[-1])))
    ap.add_argument("--device", default="0", help="GPU number or cpu")
    args = ap.parse_args()

    model = YOLO(args.model)

    def predict(pictures, size, conf, **extra):
        return model.predict(pictures, device=args.device, imgsz=size, conf=conf, verbose=False, **extra)

    for size in (CROP, WEBCAM_IMAGE):  # the first predictions are slow
        predict([np.full((size, size, 3), 114, np.uint8)], size, 0.5)

    markers = yaml.safe_load(TABLE.read_text())["fit"]
    rclpy.init()
    node, bridge = Node("object_classifier"), CvBridge()
    images, labels = OrderedDict(), Labels()
    table = [p[:2] for p in markers.values()]
    views = [Webcam(table), Webcam(table, "D435i", 2001)]
    views[1].heights = views[0].heights
    optical = {"C920": "c920_optical_frame", "D435i": "camera_color_optical_frame"}
    new, infos, valid, frames = {}, {}, {}, {}  # per camera: unseen image, CameraInfo, time of the last "valid"; tf
    seen = {"objects": [], "tf": None, "turn": 0}
    out = node.create_publisher(String, "/objects/labels", 1)

    def on_image(msg):
        images[msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec] = msg
        while len(images) > 20:
            images.popitem(last=False)
        new["D435i"] = msg

    def on_tf(msg):
        for t in msg.transforms:
            p, q = t.transform.translation, t.transform.rotation
            if t.child_frame_id.startswith(("camera_", "c920_")):
                frames[t.child_frame_id] = t.header.frame_id, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)

    def listen(on):
        """/tf also carries the robot at 125 Hz: look at it for a second now and then."""
        if on and seen["tf"] is None:
            seen["tf"] = node.create_subscription(TFMessage, "/tf", on_tf, 10)
        elif not on and seen["tf"] is not None:
            node.destroy_subscription(seen["tf"])
            seen["tf"] = None

    def camera_of(name):
        frame, chain = optical[name], []
        while frame != "base":
            if frame not in frames or len(chain) > 6:
                return None
            frame, position, quaternion = frames[frame]
            chain.append((position, quaternion))
        info = infos[name]
        camera = Camera(info.k, info.d, (0, 0, 0), (0, 0, 0, 1))
        for position, quaternion in chain:
            step = Camera(info.k, info.d, position, quaternion)
            camera.R, camera.t = step.R @ camera.R, step.R @ camera.t + step.t
        return camera

    def search():
        now = time.monotonic()
        view = views[seen["turn"]]
        seen["turn"] = 1 - seen["turn"]
        msg = new.pop(view.name, None)
        ready = view.name in infos and now - valid.get(view.name, 0.0) < 1.0
        camera = camera_of(view.name) if ready else None
        if msg is None or camera is None:
            view.tracks = {i: t for i, t in view.tracks.items() if ready and now - t["seen"] < 2.5 * WEBCAM_PERIOD}
            return
        image = bridge.imgmsg_to_cv2(msg, "bgr8")
        x0, y0, x1, y1 = view.table_area(camera, image.shape)
        if x1 - x0 < 50 or y1 - y0 < 50:
            return
        r = predict(image[y0:y1, x0:x1].copy(), WEBCAM_IMAGE, WEBCAM_KEEP, retina_masks=True)[0]
        found = [] if r.masks is None else [
            (r.names[int(c)], float(p), outline + [x0, y0])
            for c, p, outline in zip(r.boxes.cls, r.boxes.conf, r.masks.xy) if len(outline) >= 5]
        view.update(camera, found, seen["objects"], now)
        for t in view.tracks.values():
            if t["seen"] == now and t["match"] is not None:
                labels.look(t["match"], t["name"], t["conf"], now)

    def on_status(msg):
        now = time.monotonic()
        try:
            stamp, objects = parse_status(msg.data)
        except (yaml.YAMLError, KeyError, ValueError, TypeError) as e:
            return node.get_logger().warn(f"bad /objects/status: {e}", throttle_duration_sec=5.0)
        seen["objects"] = objects
        labels.keep([o["id"] for o in objects], now)
        matched = {t["match"] for view in views for t in view.tracks.values()}
        todo = [o for o in objects if min(o["box"][2:]) > 5 and o["id"] not in matched and labels.due(o["id"], now)]
        if todo and stamp in images:
            image = bridge.imgmsg_to_cv2(images[stamp], "bgr8")
            crops = [crop(image, o["box"]) for o in todo]
            for o, (_, box), r in zip(todo, crops, predict([c for c, _ in crops], CROP, MIN_CONF)):
                found = [(r.names[int(c)], float(p), b) for c, p, b in
                         zip(r.boxes.cls, r.boxes.conf, r.boxes.xyxy.cpu().numpy())]
                labels.look(o["id"], *best_name(found, box), now)
        packet = []
        for o in objects:
            name, conf = labels.name(o["id"])
            packet.append({"id": o["id"], "name": name, "conf": round(conf, 2),
                           "looks": labels.tracks[o["id"]]["looks"] if o["id"] in labels.tracks else 0})
        out.publish(String(data=json.dumps({"stamp": (stamp or 0) * 1e-9, "objects": packet,
                                            "webcam": [t for view in views for t in view.confirmed()]})))

    node.create_subscription(Image, "/camera/camera/color/image_raw", on_image, QoSProfile(depth=2))
    node.create_subscription(Image, "/webcam/image_raw", lambda m: new.update(C920=m), QoSProfile(depth=1))
    for name, info, flag in (("C920", "/webcam/camera_info", "/calibration/c920/valid"),
                             ("D435i", "/camera/camera/color/camera_info", "/calibration/d435i/valid")):
        node.create_subscription(CameraInfo, info, lambda m, n=name: infos.update({n: m}), QoSProfile(depth=1))
        node.create_subscription(Bool, flag, lambda m, n=name: valid.update({n: time.monotonic() if m.data else 0.0}), 1)
    node.create_subscription(String, "/objects/status", on_status, 1)
    node.create_subscription(TFMessage, "/tf_static", on_tf,
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    listen(True)
    node.create_timer(5.0, lambda: listen(seen["tf"] is None))
    node.create_timer(WEBCAM_PERIOD / 2, search)
    node.get_logger().info(f"ready: {args.model} on {args.device}")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
