"""Check the path from Foxglove labels to the Mac's target list without a robot."""
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mac"))
from object_memory import ObjectMemory
from object_stream import ObjectStream


class SingleView(unittest.TestCase):
    def detect(self, clear, depth=False):
        stream = ObjectStream.__new__(ObjectStream)
        stream.lock, stream.labels_t, stream.labels = threading.Lock(), time.time(), {}
        pose = dict(x=-0.45, y=0.15, z=0.026, yaw=0.8, length=0.095, width=0.061)
        stream.new = [dict(pose, id=24, views=1)] if depth else []
        stream.webcam = [dict(pose, camera=cam, id=i, name="mouse", conf=conf, match=24 if depth else None)
                         for cam, i, conf in (("C920", 1001, 0.95), ("D435i", 2001, 0.87))]
        memory = ObjectMemory()
        memory.update(stream.poll(), lambda o: False, 1, webcam_sees=lambda w: w["camera"] in clear)
        return memory.objects

    def test_blocked_higher_score_cannot_suppress_other_camera(self):
        for camera in ("C920", "D435i"):
            objects = self.detect({camera})
            self.assertEqual(list(objects), [1])
            self.assertEqual(objects[1]["source"], camera)
        self.assertFalse(self.detect(set()))
        self.assertEqual(len(self.detect({"C920", "D435i"})), 1)

    def test_clear_outline_names_unlabelled_depth_track(self):
        obj = self.detect({"D435i"}, depth=True)[1]
        self.assertEqual((obj["source"], obj["name"], obj["conf"]), ("depth", "mouse", 0.87))
