"""Run in a sourced Jazzy shell. No device, ROS driver or model required."""

import tempfile
from unittest.mock import patch, Mock
from types import SimpleNamespace
from test_core import K, D, T
import unittest
import node
from node import *


class Integration(unittest.TestCase):
    def test_modes(self):
        rclpy.init()
        try:
            for mode in MODES:
                with self.subTest(
                    mode=mode
                ), tempfile.TemporaryDirectory() as tmp, patch.object(
                    node, "ROOT", Path(tmp)
                ):
                    self.run_mode(mode)
        finally:
            rclpy.shutdown()

    def run_mode(self, mode):
        args = SimpleNamespace(
            mode=mode, calibrate=True, debug=True, udp=None, device="cpu", imgsz=320
        )
        f = Fusion(args)
        self.addCleanup(f.tx.close)
        try:
            # Intersect optical rays with a table and a 4 cm book.
            v, u = np.indices((480, 640))
            rays = (
                np.stack([(u - 320) / 600, (v - 240) / 600, np.ones_like(v)], 2)
                @ T[:3, :3].T
            )
            z = (0.04 - T[2, 3]) / rays[:, :, 2]
            top = T[:3, 3] + rays * z[:, :, None]
            mask = (abs(top[:, :, 0] + 0.4) < 0.06) & (abs(top[:, :, 1]) < 0.035)
            z[~mask] = -T[2, 3] / rays[:, :, 2][~mask]
            poly = cv2.convexHull(np.argwhere(mask)[:, ::-1].astype("f")).reshape(-1, 2)
            result = SimpleNamespace(
                names=["book"],
                masks=SimpleNamespace(xy=[poly]),
                boxes=SimpleNamespace(cls=np.array([0]), conf=np.array([0.95])),
                plot=lambda: np.zeros((480, 640, 3), "uint8"),
            )
            args.calibrate = False
            if mode != "realsense_only":
                f.model = SimpleNamespace(predict=lambda *a, **kw: [result])
            batch = {}
            for k in f.queues:
                img = (
                    np.uint16(z * 1000)
                    if k == "depth"
                    else np.zeros((480, 640, 3), "uint8")
                )
                m = f.bridge.cv2_to_imgmsg(img, "16UC1" if k == "depth" else "bgr8")
                m.header.stamp = f.get_clock().now().to_msg()
                batch[k] = m
                f.info[k] = CameraInfo(
                    width=640,
                    height=480,
                    k=K.ravel().tolist(),
                    d=D.tolist(),
                    distortion_model="plumb_bob",
                )
            from core import project

            pts = dict(zip(CFG["robot_xy"], project(T, K, D, Calibration().xyz)))
            with patch.object(node, "markers", return_value=pts):
                for _ in range(CFG["frames"]):
                    objects = f.process(batch)
                self.assertEqual(len(objects), 1)
                np.testing.assert_allclose(
                    objects[0]["top"], [-0.4, 0, 0.04], atol=0.004
                )
                f.publish(objects, f.now(), "ok")
                self.assertFalse(objects[0]["calibration_valid"])
                # Exercise the UDP gate without sending a real packet.
                with patch.object(f, "tx", Mock()) as tx:
                    args.udp = "127.0.0.1"
                    f.publish(objects, f.now(), "ok")
                    self.assertFalse(json.loads(tx.sendto.call_args.args[0])["objects"])
                    for c in f.cal.values():
                        c.status["valid"] = True
                    f.publish(objects, f.now(), "ok")
                    data, addr = tx.sendto.call_args.args
                    self.assertEqual(addr, ("127.0.0.1", 9872))
                    self.assertEqual(len(json.loads(data)["objects"]), 1)
                    f.publish(objects, f.now(), "stale inference")
                    self.assertFalse(json.loads(tx.sendto.call_args.args[0])["objects"])
                pts.clear()
                self.assertFalse(f.process(batch))
        finally:
            f.destroy_node()

    def test_pair(self):
        def frame(n):
            m = Image()
            m.header.stamp.nanosec = n * 1000000
            return m

        q = {"a": deque([frame(5), frame(20), frame(100)]), "b": deque([frame(27)])}
        self.assertIsNone(pair(q, 0.003))
        b = pair(q, 0.01)
        self.assertAlmostEqual(stamp(b["a"]), 0.02)
        self.assertEqual(len(q["a"]), 1)
        self.assertIsNone(pair(q, 0.01))
