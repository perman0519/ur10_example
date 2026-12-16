"""python -m unittest discover -s tests"""
import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ros"))
from object_classifier import Camera, Labels, Webcam, best_name, crop, footprint, parse_status  # noqa: E402


class Classifier(unittest.TestCase):
    def test_crop_keeps_the_object_where_it_says(self):
        image = np.zeros((480, 848, 3), np.uint8)
        image[236:292, 267:345] = 255
        out, box = crop(image, (267, 236, 78, 56))
        rows, cols = np.nonzero(out[..., 0] > 128)
        np.testing.assert_allclose([cols.min(), rows.min(), cols.max() + 1, rows.max() + 1], box, atol=3)
        for edge in ((0, 0, 40, 30), (820, 460, 28, 20)):
            self.assertEqual(crop(image, edge)[0].shape, (320, 320, 3))

    def test_only_a_detection_on_the_object_counts(self):
        box = np.array([96, 114, 224, 206.0])
        self.assertEqual(best_name([("mouse", 0.9, box), ("tv", 0.95, (0, 0, 320, 320)), ("cup", 0.1, box)], box),
                         ("mouse", 0.9))
        self.assertEqual(best_name([], box), (None, 0.0))

    def test_name_needs_agreeing_looks(self):
        labels = Labels()
        labels.look(1, "mouse", 0.9, 0)
        self.assertIsNone(labels.name(1)[0])
        labels.look(1, "mouse", 0.9, 0.3)
        self.assertEqual(labels.name(1)[0], "mouse")
        self.assertFalse(labels.due(1, 1.0))
        self.assertTrue(labels.due(1, 2.4))
        for k in range(4):
            labels.look(1, None, 0, 3 + k)
        self.assertIsNone(labels.name(1)[0])

    def test_single_misfire_is_no_name(self):
        labels = Labels()
        for k in range(10):
            labels.look(5, "mouse" if k == 3 else None, 0.6, k)
            self.assertIsNone(labels.name(5)[0])

    def test_status(self):
        self.assertEqual(parse_status("state: TRACKING\nstamp_ns: 5\nobjects:\n"
                                      "  - {id: 1, xyz_mm: 1 2 3, size_mm: 90 60 27, box_px: 267 236 78 56, views: 2}\n"),
                         (5, [{"id": 1, "box": (267, 236, 78, 56), "x": 0.001, "y": 0.002, "height": 0.027}]))
        self.assertEqual(parse_status("state: NO_OBJECTS\nstamp_ns: 7\nobjects:\n  []"), (7, []))
        self.assertEqual(parse_status("state: INVALID\nreason: x"), (None, []))


class C920(unittest.TestCase):
    """A 100 x 60 x 27 mm box seen by a camera placed like the real C920."""
    camera = Camera([924, 0, 660, 0, 924, 413, 0, 0, 1], [0.05, -0.14, 0, 0, 0],
                    (-1.35434, 0.36515, 0.55124), (-0.48836, 0.68852, -0.44593, 0.29764))
    markers = [(-0.211, 0.255), (-0.226, -0.316), (-0.561, -0.315), (-0.555, 0.273)]

    def outline(self, x, y, yaw, height=0.027):
        c, s = np.cos(yaw), np.sin(yaw)
        corners = [(x + c * a - s * b, y + s * a + c * b, z) for a in (-0.05, 0.05) for b in (-0.03, 0.03)
                   for z in (0, height)]
        return cv2.convexHull(np.float32(self.camera.project(corners)))[:, 0]

    def test_pose_from_one_outline(self):
        for x, y, yaw in ((-0.45, 0.15, 0.8), (-0.35, -0.2, -0.4), (-0.5, 0.0, 1.4)):
            got = footprint(self.camera, self.outline(x, y, yaw), 0.027)
            self.assertLess(np.hypot(got[0] - x, got[1] - y), 0.008)
            self.assertLess(abs((got[2] - yaw + np.pi / 2) % np.pi - np.pi / 2), 0.3)
            self.assertAlmostEqual(got[3], 0.10, delta=0.02)
            self.assertAlmostEqual(got[4], 0.06, delta=0.02)

    def test_tracks_confirm_match_and_forget(self):
        webcam = Webcam(self.markers)
        depth = [{"id": 24, "x": -0.455, "y": 0.18, "height": 0.026}]
        for k in range(4):
            self.assertEqual(len(webcam.confirmed()), k >= 3)
            webcam.update(self.camera, [("mouse", 0.88, self.outline(-0.44, 0.155, 0.8))], depth, k * 0.25)
        t = webcam.confirmed()[0]
        self.assertEqual((t["name"], t["match"], t["z"]), ("mouse", 24, 0.026))
        webcam.update(self.camera, [("mouse", 0.88, self.outline(-0.44, 0.155, 0.8))], [], 1.0)
        self.assertEqual((webcam.confirmed()[0]["id"], webcam.confirmed()[0]["match"]), (t["id"], None))
        self.assertEqual(webcam.heights["mouse"], 0.026)
        webcam.update(self.camera, [], [], 1.25)
        self.assertEqual(len(webcam.confirmed()), 1)
        webcam.update(self.camera, [], [], 3.0)
        self.assertEqual(webcam.confirmed(), [])

    def test_outside_the_table_is_ignored(self):
        webcam = Webcam(self.markers)
        for k in range(4):
            webcam.update(self.camera, [("mouse", 0.9, self.outline(-0.1, 0.1, 0))], [], k)
        self.assertEqual(webcam.confirmed(), [])

    def test_weak_detection_only_keeps_a_known_object(self):
        webcam = Webcam(self.markers)
        weak, strong = ([("mouse", c, self.outline(-0.44, 0.155, 0.8))] for c in (0.3, 0.8))
        for k in range(4):
            webcam.update(self.camera, weak, [], k * 0.25)
        self.assertEqual(webcam.confirmed(), [])
        for k in range(4, 16):
            webcam.update(self.camera, strong if k < 8 else weak, [], k * 0.25)
        self.assertEqual(len(webcam.confirmed()), 1)


if __name__ == "__main__":
    unittest.main()
