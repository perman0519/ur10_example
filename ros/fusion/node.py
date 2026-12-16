"""ROS input, latest frame pairing and observation only output."""

import argparse, socket, time, json
from collections import deque
from pathlib import Path
import numpy as np
import cv2
from scipy.spatial.transform import Rotation
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from threading import Lock
from glob import glob
import psutil
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image, CompressedImage, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header, String
from core import (
    Calibration,
    CFG,
    ROOT,
    HEIGHTS,
    DEFAULT_HEIGHT,
    markers,
    cloud,
    clusters,
    match,
    rectangle,
    box_quaternion,
    describe,
    smooth,
    object_pose,
)

MODES = ["webcam_only", "realsense_only", "sensor_fusion"]
BASE = "base"
TOPICS = {
    "c920": "/c920/image_raw",
    "d435i_color": "/camera/camera/color/image_raw",
    "depth": "/camera/camera/aligned_depth_to_color/image_raw",
}


def stamp(msg):
    t = msg.header.stamp
    return t.sec + t.nanosec * 1e-9


def pair(queues, slop):
    if not all(queues.values()):
        return
    pivot = min(stamp(q[-1]) for q in queues.values())
    chosen = {k: min(q, key=lambda m: abs(stamp(m) - pivot)) for k, q in queues.items()}
    times = list(map(stamp, chosen.values()))
    if max(times) - min(times) > slop:
        return
    for k, q in queues.items():
        while q and stamp(q[0]) <= stamp(chosen[k]):
            q.popleft()
    return chosen


class Fusion(Node):
    def __init__(self, args):
        super().__init__("fusion")
        self.args = args
        self.bridge = CvBridge()
        self.tf = TransformBroadcaster(self)
        self.out = self.create_publisher(String, "/fusion/result", 1)
        self.boxes = self.create_publisher(MarkerArray, "/fusion/markers", 1)
        self.debug = {}
        self.info = {}
        self.cal = {}
        self.lens = {}
        self.lock = Lock()
        self.queues = {}
        self.previous = []
        self.last = time.monotonic()
        self.saved_status = {}
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.model = None
        self.last_count = 0
        if args.mode != "realsense_only" and not args.calibrate:
            from ultralytics import YOLO

            self.model = YOLO(str(args.model))
            if self.model.task != "segment":
                raise ValueError("segmentation weights required")
        keys = [["c920"], ["d435i_color", "depth"], list(TOPICS)][
            MODES.index(args.mode)
        ]
        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        for k in keys:
            self.queues[k] = deque(maxlen=5)
            self.create_subscription(
                Image, TOPICS[k], lambda m, key=k: self.receive(key, m), qos
            )
            if k != "depth":
                self.cal[k] = Calibration()
                self.create_subscription(
                    CameraInfo,
                    TOPICS[k].replace("image_raw", "camera_info"),
                    lambda m, key=k: self.info.update({key: m}),
                    qos,
                )
        self.processing = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.01, self.tick, callback_group=self.processing)

    def receive(self, key, msg):
        with self.lock:
            self.queues[key].append(msg)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        with self.lock:
            batch = pair(self.queues, CFG["slop"])
        if batch is None:
            if time.monotonic() - self.last > CFG["max_age"]:
                self.invalidate("waiting for synchronized images")
            return
        t = min(map(stamp, batch.values()))
        try:
            if not 0 <= self.now() - t <= CFG["max_age"]:
                raise ValueError("stale input")
            objects = self.process(batch)
            if self.now() - t > CFG["max_age"]:
                self.previous = []
                self.publish([], t, "stale inference")
                return
            if not all(c.status["valid"] for c in self.cal.values()):
                if getattr(self, "was_valid", False):
                    self.previous = []
                self.was_valid = False
            elif not getattr(self, "was_valid", False):
                self.previous = []
                self.was_valid = True
            self.previous = smooth(objects, self.previous)
            self.publish(
                self.previous,
                t,
                (
                    "ok"
                    if all(c.T is not None for c in self.cal.values())
                    else "calibrating"
                ),
            )
        except Exception as exc:
            if not rclpy.ok():
                return
            self.invalidate(f"{type(exc).__name__} {exc}")

    def invalidate(self, reason):
        for c in self.cal.values():
            c.reset()
        self.previous = []
        with self.lock:
            for queue in self.queues.values():
                queue.clear()
        self.publish([], self.now(), reason)

    def process(self, batch):
        self.diagnostics = {}
        frames = {}
        depth = None
        if "depth" in batch:
            m = batch["depth"]
            color = batch["d435i_color"]
            if (m.width, m.height, m.header.frame_id) != (
                color.width,
                color.height,
                color.header.frame_id,
            ) or m.encoding not in ("16UC1", "32FC1"):
                raise ValueError("aligned depth mismatch")
            depth = self.bridge.imgmsg_to_cv2(m).astype(float)
            if m.encoding == "16UC1":
                depth *= 0.001

        self.skew = max(map(stamp, batch.values())) - min(map(stamp, batch.values()))
        for k, c in self.cal.items():
            m = batch[k]
            i = self.info[k]
            if (i.width, i.height, i.header.frame_id) != (
                m.width,
                m.height,
                m.header.frame_id,
            ) or i.distortion_model not in ("plumb_bob", "rational_polynomial"):
                raise ValueError("camera info mismatch")
            K, D = np.array(i.k).reshape(3, 3), np.array(i.d)
            if k in self.lens and any(
                not np.array_equal(a, b) for a, b in zip(self.lens[k], (K, D))
            ):
                c.reset()
            self.lens[k] = K, D
            frame = self.bridge.imgmsg_to_cv2(m, "bgr8")
            frames[k] = frame.copy()
            overlay = frame.copy()
            before = c.T
            found = markers(overlay, K, D)
            T = c.update(found, K, D, depth if k == "d435i_color" else None, stamp(m))
            c.status["ids"] = list(found)
            if self.args.debug:
                self.image(k, overlay, m.header)
            if T is not None:
                tr = TransformStamped(
                    header=Header(frame_id=BASE, stamp=m.header.stamp),
                    child_frame_id="fusion_" + k + "_optical",
                )
                (
                    tr.transform.translation.x,
                    tr.transform.translation.y,
                    tr.transform.translation.z,
                ) = T[:3, 3]
                q = tr.transform.rotation
                q.x, q.y, q.z, q.w = Rotation.from_matrix(T[:3, :3]).as_quat()
                self.tf.sendTransform(tr)
                if before is None or self.saved_status.get(k) != c.status["valid"]:
                    path = ROOT / "out" / "fusion" / (k + ".json")
                    path.parent.mkdir(exist_ok=True, parents=True)
                    path.with_suffix(".tmp").write_text(
                        json.dumps(
                            dict(
                                T_base_cam=T.tolist(),
                                K=K.tolist(),
                                D=D.tolist(),
                                timestamp=stamp(m),
                                **c.status,
                            ),
                            indent=2,
                        )
                    )
                    path.with_suffix(".tmp").replace(path)
                    self.saved_status[k] = c.status["valid"]
        ready = all(c.T is not None for c in self.cal.values())
        if self.args.calibrate or (not ready and not self.args.debug):
            return []
        det = []
        objects = []
        if self.model:
            frame = frames["c920"]
            result = self.model.predict(
                frame,
                device=self.args.device,
                imgsz=self.args.imgsz,
                conf=0.35,
                retina_masks=True,
                verbose=False,
            )[0]
            if self.args.debug:
                self.image("segmentation", result.plot(), batch["c920"].header)
            self.diagnostics["classes"] = [
                result.names[int(i)] for i in result.boxes.cls.tolist()
            ]
            if result.masks is not None:
                for poly, cls, conf in zip(
                    result.masks.xy,
                    result.boxes.cls.tolist(),
                    result.boxes.conf.tolist(),
                ):
                    name = result.names[int(cls)]
                    if len(poly) >= 3 and name in HEIGHTS:
                        det.append((name, conf, poly))
            if not ready:
                return []
            cam = (self.cal["c920"].T, *self.lens["c920"])
            if "depth" not in batch:
                for name, conf, poly in det:
                    h = HEIGHTS.get(name, DEFAULT_HEIGHT)
                    x, y, yaw, l, w = object_pose(poly, *cam, h)
                    if np.all(np.array(CFG["roi"][0]) <= [x, y, h]) and np.all(
                        np.array(CFG["roi"][1]) >= [x, y, h]
                    ):
                        objects.append(
                            describe(
                                dict(
                                    name=name,
                                    conf=conf,
                                    x=x,
                                    y=y,
                                    z=h,
                                    yaw=yaw,
                                    length=l,
                                    width=w,
                                    height=h,
                                    normal=[0, 0, 1],
                                    pose_confidence=conf,
                                    yaw_valid=l > 1.12 * w,
                                )
                            )
                        )
                return objects
        if not ready:
            return []
        m = batch["depth"]
        p = cloud(depth, self.cal["d435i_color"].T, *self.lens["d435i_color"])
        plane, groups = clusters(p)
        self.plane = plane
        if self.args.debug:
            header = Header(stamp=m.header.stamp, frame_id=BASE)
            self.points(
                "filtered", np.vstack(groups) if groups else np.empty((0, 3)), header
            )
            self.points(
                "table", p[abs(p @ plane[0] - plane[1]) < CFG["plane_tol"]], header
            )
        matches = match(groups, det, frame.shape, *cam) if self.model else {}
        self.diagnostics.update(
            clusters=len(groups), masks=len(det), matches=len(matches)
        )
        for j, g in enumerate(groups):
            if self.model and j not in matches:
                continue
            o = rectangle(g, plane)
            if not o:
                continue
            name, conf, ratio = matches.get(j, ("object", 1.0, 1.0))
            o.update(
                name=name,
                conf=conf,
                normal=plane[0].tolist(),
                pose_confidence=conf * ratio * min(1, o["support"] / 80),
            )
            if self.args.debug:
                self.points("object_" + str(len(objects)), g, header)
            objects.append(describe(o))
        return objects

    def image(self, k, frame, header):
        if k not in self.debug:
            self.debug[k] = self.create_publisher(
                CompressedImage, "/fusion/" + k + "/compressed", 1
            )
        msg = self.bridge.cv2_to_compressed_imgmsg(frame)
        msg.header = header
        self.debug[k].publish(msg)

    def points(self, k, p, header):
        if k not in self.debug:
            self.debug[k] = self.create_publisher(PointCloud2, "/fusion/" + k, 1)
        self.debug[k].publish(create_cloud_xyz32(header, p.astype("f")))

    def publish(self, objects, t, state):
        now = self.now()
        valid = all(c.status["valid"] for c in self.cal.values()) and state == "ok"
        for o in objects:
            o.update(source=self.args.mode, timestamp=t, calibration_valid=valid)
        stats = {k: c.status for k, c in self.cal.items()}
        gpu = None
        try:
            gpu = (
                float(Path(glob("/sys/devices/platform/*gpu*/load")[0]).read_text())
                / 10
            )
        except (IndexError, OSError, ValueError):
            pass
        packet = dict(
            t=now,
            timestamp=t,
            source=self.args.mode,
            objects=objects,
            state=state,
            calibration_valid=valid,
            calibration=stats,
            diagnostics=getattr(self, "diagnostics", {}),
            skew=getattr(self, "skew", None),
            latency=now - t,
            fps=1 / max(0.0001, time.monotonic() - self.last),
            cpu=psutil.cpu_percent(),
            gpu=gpu,
            memory=psutil.Process().memory_info().rss,
        )
        if state == "ok" and hasattr(self, "plane"):
            packet["table"] = [*self.plane[0], self.plane[1]]
        if len(self.cal) == 2 and all(c.T is not None for c in self.cal.values()):
            packet["T_c920_d435i_color"] = (
                np.linalg.inv(self.cal["c920"].T) @ self.cal["d435i_color"].T
            ).tolist()
        self.out.publish(String(data=json.dumps(packet, allow_nan=False)))
        self.last = time.monotonic()
        if self.args.udp:
            packet["objects"] = [
                o
                for o in objects
                if valid and o["pose_confidence"] >= 0.6 and o["yaw_valid"]
            ][:8]
            self.tx.sendto(json.dumps(packet).encode(), (self.args.udp, 9872))
        markers_out = [Marker(action=Marker.DELETEALL)]
        for o in objects:
            for kind in (Marker.CUBE, Marker.SPHERE, Marker.TEXT_VIEW_FACING):
                m = Marker(header=Header(frame_id=BASE), id=len(markers_out), type=kind)
                pos = m.pose.position
                pos.x, pos.y, pos.z = map(float, o["center"])
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = m.scale.z = 0.012
                m.color.g, m.color.a = 1.0, 0.85
                if kind == Marker.CUBE:
                    m.scale.x, m.scale.y, m.scale.z = (
                        o["length"],
                        o["width"],
                        o["height"],
                    )
                    q = m.pose.orientation
                    q.x, q.y, q.z, q.w = box_quaternion(o)
                    m.color.a = 0.3
                elif kind == Marker.TEXT_VIEW_FACING:
                    pos.z = o["z"] + 0.04
                    m.scale.z = 0.018
                    m.text = "%s %.3f %.3f %.3f yaw %.2f" % (
                        o["name"],
                        *o["top"],
                        o["yaw"],
                    )
                markers_out.append(m)
        if self.args.debug and "depth" in self.queues:
            for i in range(len(objects), self.last_count):
                self.points(
                    "object_" + str(i),
                    np.empty((0, 3)),
                    Header(frame_id=BASE, stamp=self.get_clock().now().to_msg()),
                )
            self.last_count = len(objects)
        self.boxes.publish(MarkerArray(markers=markers_out))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=MODES)
    ap.add_argument("--model", default=ROOT / "models/yolo/yolo11s-seg.pt")
    ap.add_argument("--device", default=None)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--udp")
    ap.add_argument("--debug", action="store_true")
    ap.add_argument("--calibrate", action="store_true")
    args, extra = ap.parse_known_args()
    rclpy.init(args=extra)
    node = Fusion(args)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.tx.close()
        node.destroy_node()


if __name__ == "__main__":
    main()
