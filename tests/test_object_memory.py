"""python -m unittest discover -s tests"""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mac"))
from object_memory import ObjectMemory  # noqa: E402


def thing(ident, x, y, length=0.1, width=0.06, z=0.03, name=None, judged=None):
    return {"id": ident, "x": x, "y": y, "z": z, "yaw": 0.3, "length": length, "width": width, "views": 2,
            "observations": 9, "name": name, "conf": 0.9 if name else 0.0,
            "judged": name is not None if judged is None else judged}


class Memory(unittest.TestCase):
    def setUp(self):
        self.memory, self.covered, self.time = ObjectMemory(), [], 0.0

    def hidden(self, o):
        return any(np.hypot(o["x"] - x, o["y"] - y) < 0.05 for x, y in self.covered)

    def run_for(self, found, seconds=2.0, labelled=True):
        renamed = {}
        for _ in range(round(seconds * 10)):
            self.time += 0.1
            renamed.update(self.memory.update([dict(o) for o in found], self.hidden, self.time, labelled))
        return renamed

    def ids(self):
        return set(self.memory.objects)

    def test_hidden_object_is_kept_for_a_minute(self):
        self.run_for([thing(1, -0.4, 0, name="mouse")])
        self.covered = [(-0.4, 0)]
        self.run_for([], 50)
        self.assertTrue(self.memory.objects[1]["hidden"])
        self.run_for([], 15)
        self.assertEqual(self.ids(), set())

    def test_one_mouse_keeps_its_number_whatever_the_jetson_counts(self):
        self.run_for([thing(47, -0.4, 0, name="mouse")])
        self.assertEqual(self.ids(), {1})
        self.run_for([], 5)  # taken away
        self.assertEqual(self.ids(), set())
        self.run_for([thing(56, -0.5, 0.2)], 0.5)  # comes back elsewhere, not recognised yet ...
        self.run_for([thing(56, -0.5, 0.2, name="mouse")], 1)
        self.assertEqual(self.ids(), {1})
        self.run_for([thing(57, -0.5, 0.2, name="mouse")], 1)  # new Jetson id at the same place
        self.run_for([thing(57, -0.3, 0.1, name="mouse")], 1)  # carried in view
        self.assertEqual(self.ids(), {1})

    def test_moved_while_the_arm_covers_a_half_seen_mouse(self):
        """Screenshot of 2026-12-16 14:26: #47 was last measured as 64 x 44 mm, the mouse lay elsewhere as #56."""
        self.run_for([thing(47, -0.456, 0.238, 0.064, 0.044, 0.020, name="mouse")])
        self.covered = [(-0.456, 0.238)]
        self.run_for([])
        self.run_for([thing(56, -0.497, 0.035, 0.096, 0.067, 0.023)], 0.4)
        self.run_for([thing(56, -0.497, 0.035, 0.096, 0.067, 0.023, name="mouse")], 0.2)
        self.assertEqual(self.ids(), {1})
        self.assertEqual((self.memory.objects[1]["x"], self.memory.objects[1]["hidden"]), (-0.497, False))

    def test_the_chosen_number_follows(self):
        self.run_for([thing(5, -0.4, 0, name="mouse")])
        self.covered = [(-0.4, 0)]
        self.run_for([])
        self.run_for([thing(6, -0.5, 0.2)], 0.3)
        self.assertEqual(self.ids(), {1, 2})
        self.assertEqual(self.run_for([thing(6, -0.5, 0.2, name="mouse")], 0.2), {2: 1})

    def test_other_class_is_another_object(self):
        self.run_for([thing(1, -0.44, -0.31, name="mouse")])
        self.covered = [(-0.44, -0.31)]
        self.run_for([])
        self.run_for([thing(2, -0.54, 0.07, name="cup")])
        self.run_for([thing(2, -0.54, 0.07, name="cup"), thing(3, -0.3, 0.1, judged=True)])
        self.assertEqual(self.ids(), {1, 2, 3})
        self.assertTrue(self.memory.objects[1]["hidden"])

    def test_size_decides_without_classes(self):
        self.run_for([thing(20, -0.44, -0.31)])
        self.covered = [(-0.44, -0.31)]
        self.run_for([])
        self.run_for([thing(30, -0.54, 0.07, 0.2, 0.15, 0.1)], 0.3)
        self.assertEqual(self.ids(), {1, 2})
        self.run_for([thing(31, -0.3, 0.1), thing(30, -0.54, 0.07, 0.2, 0.15, 0.1)], 0.3, labelled=False)
        self.assertEqual(len(self.ids()), 2)

    def test_two_mice_stay_two(self):
        a, b = thing(20, -0.44, -0.31, name="mouse"), thing(21, -0.3, 0.1, name="mouse")
        self.run_for([a, b])
        self.covered = [(-0.44, -0.31)]
        self.run_for([b])
        self.run_for([{**b, "id": 40}])
        self.assertEqual(self.ids(), {1, 2})
        self.assertEqual((self.memory.objects[1]["hidden"], self.memory.objects[2]["hidden"]), (True, False))

    def test_taking_one_mouse_away_does_not_rename_the_other(self):
        a, b = thing(20, -0.44, -0.31, name="mouse"), thing(21, -0.3, 0.1, name="mouse")
        self.run_for([a, b])
        self.run_for([b], 3.0)
        self.assertEqual(self.ids(), {2})

    def test_two_candidates_keep_the_memory(self):
        self.run_for([thing(20, -0.44, -0.31, name="mouse")])
        self.covered = [(-0.44, -0.31)]
        self.run_for([])
        self.run_for([thing(50, -0.3, 0.1, name="mouse"), thing(51, -0.5, 0.2, name="mouse")])
        self.assertTrue(self.memory.objects[1]["hidden"])

    def test_taken_away_in_plain_view(self):
        self.run_for([thing(1, -0.4, 0)])
        self.run_for([], 1.2)
        self.assertEqual(self.ids(), {1})
        self.run_for([], 1.0)
        self.assertEqual(self.ids(), set())

    def test_robot_seen_as_object_is_ignored(self):
        self.run_for([thing(1, -0.4, 0)])
        self.covered = [(-0.4, 0)]
        self.run_for([thing(5, -0.41, 0.01, 0.2, 0.2, 0.14)])
        self.assertEqual(self.ids(), {1})
        self.assertEqual(self.memory.objects[1]["x"], -0.4)

    def test_name_survives_a_classifier_pause(self):
        self.run_for([thing(1, -0.4, 0, name="mouse")])
        self.run_for([thing(1, -0.4, 0)])
        self.assertEqual(self.memory.objects[1]["name"], "mouse")
        self.run_for([thing(1, -0.4, 0, judged=True)])
        self.assertIsNone(self.memory.objects[1]["name"])

    def test_c920_takes_over_where_the_arm_hides_the_object_from_the_d435i(self):
        seen = {"x": -0.433, "y": 0.156, "z": 0.026, "yaw": 0.8, "length": 0.095, "width": 0.061}
        piece = {**thing(24, -0.455, 0.18, 0.07, 0.03, 0.026, name="mouse"), "depth": True, "webcam": seen}
        only = {**thing(1001, name="mouse", **{k: seen[k] for k in ("x", "y", "z", "length", "width")}),
                "depth": False, "webcam": seen}
        self.covered = [(-0.433, 0.156)]

        def step(found, c920):
            self.time += 0.1
            self.memory.update([dict(o) for o in found], self.hidden, self.time, webcam_sees=lambda o: c920)
            return dict(self.memory.objects)

        self.assertEqual(step([piece], False), {})
        got = step([piece], True)[1]
        self.assertEqual((got["x"], got["length"], got["source"], got["hidden"]), (-0.433, 0.095, "C920", False))
        self.assertEqual(set(step([only], True)), {1})  # the depth lost it completely: keeps its number
        self.assertEqual(set(step([piece], True)), {1})
        self.covered = []
        self.assertEqual(step([piece], True)[1]["source"], "depth")

    def test_no_double_entry_at_one_place(self):
        a = thing(2, -0.43, 0.15, name="mouse")
        self.run_for([a, thing(3, -0.3, 0.1, name="mouse")])
        self.covered = [(-0.3, 0.1)]
        self.run_for([a])
        self.assertEqual(self.ids(), {1, 2})
        self.memory.objects[2].update(x=-0.432, y=0.151)
        self.run_for([a], 0.2)
        self.assertEqual(self.ids(), {1})

    def test_one_camera_is_enough(self):
        """Screenshot of 2026-12-16: mouse between marker and hand, C920 0.92, nothing in the depth."""
        for camera in ("C920", "D435i"):
            self.memory = ObjectMemory()
            seen = {**thing(1002, -0.5, 0.2, name="mouse"), "depth": False, "camera": camera}
            seen["webcam"] = dict(seen)
            self.memory.update([seen], self.hidden, 1.0, webcam_sees=lambda o: False)
            self.assertEqual(self.ids(), set())
            self.memory.update([seen], self.hidden, 1.1, webcam_sees=lambda o: True)
            self.assertEqual(self.memory.objects[1]["source"], camera)

    def test_unsure_outline_needs_depth(self):
        seen = {**thing(1002, -0.5, 0.2, name="mouse"), "depth": False, "camera": "C920", "conf": 0.52}
        seen["webcam"] = dict(seen)
        self.memory.update([seen], self.hidden, 1.0, webcam_sees=lambda o: True)
        self.assertEqual(self.ids(), set())
        self.memory.update([seen], self.hidden, 1.1, webcam_sees=lambda o: True, depth_live=False)
        self.assertEqual(self.ids(), {1})

if __name__ == "__main__":
    unittest.main()
