"""Synthetic mirrored landmarks and real loopback datagrams. No camera required."""
import json
import math
import socket
import time
from types import SimpleNamespace
import unittest

from filters import PoseFilter
from gesture import Selector, measure
from hand_tracker import CONFIG, Sender
from mock_hand import sample


def landmarks(scale=1, offset=0):
    points = [SimpleNamespace(x=0.5 + offset, y=0.5, z=0) for _ in range(21)]
    for index, x, y in [(0, 0, 0.1), (5, -0.08, -0.08), (9, 0, -0.1),
                        (13, 0.04, -0.09), (17, 0.08, -0.08), (4, -0.1, 0), (8, 0, -0.2)]:
        points[index].x += x * scale
        points[index].y += y * scale
    return points


def label(side="Right", score=0.95):
    return SimpleNamespace(category_name=side, score=score)


class CameraTest(unittest.TestCase):
    def test_pinch_scale_and_center(self):
        a = measure(landmarks(), label(), 1).pose
        b = measure(landmarks(1.5), label(), 1).pose
        self.assertAlmostEqual(b["palm_scale"] / a["palm_scale"], 1.5)
        self.assertAlmostEqual(a["pinch_ratio"], b["pinch_ratio"])
        points = landmarks()
        points[8] = points[4]
        closed = measure(points, label(), 1).pose
        self.assertEqual(closed["pinch_ratio"], 0)
        for key in ("x", "y", "palm_scale", "roll"):
            self.assertEqual(a[key], closed[key])

    def test_aspect_and_tilt(self):
        points = landmarks()
        start = measure(points, label(), 1).pose
        for p in points:
            p.y = 0.5 + (p.y - 0.5) * 16 / 9
        wide = measure(points, label(), 16 / 9).pose
        self.assertAlmostEqual(start["pinch_ratio"], wide["pinch_ratio"])
        points[5].x += 0.03
        points[17].x -= 0.03
        points[9].z = -0.5
        tilted = measure(points, label(), 16 / 9).pose
        self.assertAlmostEqual(tilted["palm_scale"], start["palm_scale"])

    def test_invalid_and_two_hands(self):
        for value in (math.nan, math.inf, -0.5):
            bad = landmarks()
            bad[2].x = value
            self.assertIsNone(measure(bad, label(), 1))
        self.assertIsNone(measure(landmarks()[:-1], label(), 1))
        self.assertIsNone(measure(landmarks(0), label(), 1))
        selector = Selector()

        def choose(*hands):
            result = SimpleNamespace(hand_landmarks=[p for p, _ in hands],
                                     handedness=[[category] for _, category in hands])
            return selector.select(result, 1, 0.6)

        right = landmarks(), label()
        left = landmarks(offset=0.2), label("Left", 0.99)
        self.assertEqual(choose(right).side, "Right")
        self.assertEqual(choose(left, right).side, "Right")
        self.assertIsNone(choose(left))
        self.assertEqual(choose(left).side, "Left")
        self.assertIsNone(choose((landmarks(offset=0.2), label("Left", 0.4))))
        self.assertEqual(choose(right).side, "Right")
        self.assertIsNone(choose((landmarks(offset=0.25), label())))

    def test_filter_roll_seam_pinch_and_loss(self):
        f = PoseFilter(json.loads(CONFIG.read_text())["ema_seconds"])
        a = dict(sample(0), roll=math.pi - 0.1)
        b = dict(sample(3), roll=-math.pi + 0.1)
        f.update(1, a)
        out = f.update(1.03, b)
        self.assertGreater(abs(out["roll"]), 3)
        self.assertLess(b["pinch_ratio"], out["pinch_ratio"])
        self.assertLess(out["pinch_ratio"], a["pinch_ratio"])
        self.assertIsNone(f.update(1.04, None))
        self.assertEqual(f.update(1.08, b), b)

    def test_sender_marks_loss_across_packets(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(1)
            sender = Sender(receiver.getsockname()[1])
            self.addCleanup(sender.socket.close)
            for pose in (sample(0), None, sample(1)):
                sender.send(time.monotonic(), pose, 0.95 if pose else 0)
            first, lost, last = [json.loads(receiver.recv(2048)) for _ in range(3)]
            self.assertEqual(first["hand"], sample(0))
            self.assertFalse(lost["tracking"])
            self.assertGreater(last["seq"], lost["seq"])
            self.assertNotEqual(first["track"], last["track"])


if __name__ == "__main__":
    unittest.main()
