import unittest
from core import *

K = np.array([[600.0, 0, 320], [0, 600.0, 240], [0, 0, 1.0]])
D = np.zeros(5)
T = np.eye(4)
T[:3, :3] = Rotation.from_euler("x", 2.8).as_matrix()
T[:3, 3] = [-0.4, 0.35, 1.0]


class Tests(unittest.TestCase):
    def test_pose(self):
        c = Calibration(dict(CFG, checks={"10": [-0.4, 0, 0]}))
        pts = dict(zip(CFG["robot_xy"], project(T, K, D, c.xyz)))
        pts["10"] = project(T, K, D, [[-0.4, 0, 0]])[0]
        for _ in range(CFG["frames"]):
            pose = c.update(pts, K, D)
        np.testing.assert_allclose(pose, T, atol=1e-5)
        self.assertTrue(c.status["valid"])
        pts["10"] += 10
        c.update(pts, K, D)
        self.assertFalse(c.status["valid"])
        pts["0"] = pts["0"] + 5
        self.assertIsNone(c.update(pts, K, D))

    def test_plane(self):
        x, y = np.mgrid[-0.54:-0.22:0.004, -0.25:0.25:0.004]
        z = 0.02 * x + 0.01 * y + 0.008
        table = np.stack([x, y, z], 2).reshape(-1, 3)
        top = table[((abs(x + 0.4) < 0.061) & (abs(y) < 0.031)).ravel()] + [0, 0, 0.05]
        plane, groups = clusters(np.vstack([table, top]))
        self.assertEqual(len(groups), 1)
        o = rectangle(groups[0], plane)
        self.assertAlmostEqual(o["height"], 0.05, places=4)
        self.assertAlmostEqual(o["length"], 0.12, places=3)
        poly = cv2.convexHull(project(T, K, D, top).astype("f"))
        det = [("book", 0.9, poly)]
        self.assertIn(0, match(groups, det, (480, 640), T, K, D))
        self.assertFalse(match(groups, det * 2, (480, 640), T, K, D))
        self.assertEqual(smooth([], [o]), [])

    def test_marker(self):
        ar = cv2.aruco
        image = np.full((480, 640, 3), 255, "uint8")
        draw = (
            ar.generateImageMarker
            if hasattr(ar, "generateImageMarker")
            else ar.drawMarker
        )
        image[180:300, 260:380] = draw(DICT, 2, 120)[:, :, None]
        pts = markers(image, K, D)
        np.testing.assert_allclose(pts["2"], [319.5, 239.5], atol=1)

    def test_depth(self):
        depth = np.zeros((480, 640))
        depth[0, 0] = np.nan
        depth[0, 2] = np.inf
        with self.assertRaises(ValueError):
            cloud(depth, T, K, D)

    def test_filter(self):
        a = describe(
            dict(
                name="book",
                x=0.0,
                y=0.0,
                z=0.03,
                height=0.03,
                width=0.05,
                length=0.1,
                yaw=1.56,
                normal=[0, 0, 1],
            )
        )
        b = describe(dict(a, x=0.002, yaw=-1.56))
        filtered = smooth([b], [a])[0]
        self.assertAlmostEqual(filtered["x"], 0.001)
        self.assertAlmostEqual(abs(filtered["yaw"]), np.pi / 2)
        c = describe(dict(a, x=0.03))
        self.assertEqual(smooth([c], [a])[0]["x"], 0.03)

    def test_packet(self):
        from vision_packet import candidates

        legacy = dict(
            x=0.0,
            y=0.1,
            z=0.02,
            name="book",
            conf=0.9,
            yaw=0.1,
            length=0.12,
            width=0.06,
        )
        self.assertEqual(candidates(dict(objects=[legacy]), 5), [legacy])
        o = dict(
            legacy,
            calibration_valid=True,
            source="sensor_fusion",
            height=0.02,
            yaw_valid=True,
            timestamp=4.8,
            pose_confidence=0.8,
        )
        packet = dict(
            objects=[o], source="sensor_fusion", state="ok", calibration_valid=True
        )
        self.assertEqual(candidates(packet, 5), [o])
        self.assertEqual(candidates(packet, 6), [])
        self.assertFalse(candidates(dict(packet, calibration_valid=False), 5))
        for key, value in [
            ("pose_confidence", 0.1),
            ("x", np.nan),
            ("yaw_valid", False),
            ("calibration_valid", False),
        ]:
            self.assertFalse(
                candidates(dict(packet, objects=[dict(o, **{key: value})]), 5)
            )

    def test_oriented_box(self):
        rot = Rotation.from_euler("zyx", [0.48, 0.19, -0.03]).as_matrix()
        n = rot[:, 2]
        x, y = np.mgrid[-0.08:0.081:0.004, -0.04:0.041:0.004]
        top = np.stack([x, y, np.full_like(x, 0.07)], 2).reshape(-1, 3) @ rot.T
        o = rectangle(top, (n, 0.0))
        o["normal"] = n.tolist()
        self.assertAlmostEqual(o["length"], 0.16, places=5)
        self.assertAlmostEqual(o["width"], 0.08, places=5)
        np.testing.assert_allclose(describe(o)["bottom"], np.zeros(3), atol=1e-6)
        np.testing.assert_allclose(
            Rotation.from_quat(box_quaternion(o)).as_matrix(), rot, atol=1e-5
        )

    def test_occlusion(self):
        cam = T.copy()
        cam[0, 3] += 0.18
        x, y = np.mgrid[-0.45:-0.35:0.005, -0.04:0.04:0.005]
        front = np.stack([x, y, np.full_like(x, 0.08)], 2).reshape(-1, 3)
        back = cam[:3, 3] + (front - cam[:3, 3]) * 1.05
        mask = cv2.convexHull(project(cam, K, D, front).astype("f"))
        pairs = match([back, front], [("book", 0.9, mask)], (480, 640), cam, K, D)
        self.assertEqual(list(pairs), [1])

    def test_partial_observations(self):
        c = Calibration(dict(CFG, checks={"10": [-0.4, 0, 0]}))
        pts = dict(zip(CFG["robot_xy"], project(T, K, D, c.xyz)))
        pts["10"] = project(T, K, D, [[-0.4, 0, 0]])[0]
        for i in range(16):
            visible = {k: v for k, v in pts.items() if k != str(i % 2)}
            pose = c.update(visible, K, D, stamp=i * 0.1)
        np.testing.assert_allclose(pose, T, atol=1e-5)
        self.assertTrue(c.status["valid"])
        self.assertIsNotNone(
            c.update({k: pts[k] for k in ("1", "2", "10")}, K, D, stamp=1.6)
        )
        self.assertFalse(c.status["valid"])
        self.assertIsNone(c.update(visible, K, D, stamp=3.0))

    def test_depth_three(self):
        c = Calibration()
        pts = dict(zip(CFG["robot_xy"], project(T, K, D, c.xyz)))
        del pts["0"]
        depth = np.zeros((480, 640))
        for i, p in pts.items():
            u, v = np.rint(p).astype(int)
            depth[v - 4 : v + 5, u - 4 : u + 5] = (c.xyz[int(i)] - T[:3, 3]) @ T[:3, 2]
        for _ in range(CFG["frames"]):
            pose = c.update(pts, K, D, depth)
        self.assertEqual(c.status["method"], "depth3")
        np.testing.assert_allclose(pose, T, atol=1e-6)
        c.reset()
        for _ in range(CFG["frames"]):
            pose = c.update(pts, K, D, depth * 0)
        self.assertIsNone(pose)

    def test_depth_failure_keeps_rgb_history(self):
        c = Calibration()
        points = dict(zip(CFG["robot_xy"], project(T, K, D, c.xyz)))
        missing = {k:v for k,v in points.items() if k != "0"}
        invalid = np.zeros((480,640))
        for _ in range(CFG["frames"]-1):
            self.assertIsNone(c.update(points, K, D, invalid))
        self.assertIsNone(c.update(missing, K, D, invalid))
        self.assertFalse(c.status["valid"])
        np.testing.assert_allclose(c.update(points, K, D, invalid), T, atol=1e-5)
