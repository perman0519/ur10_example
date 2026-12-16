import io
import unittest
from contextlib import redirect_stdout
from math import pi
from benchmark import report


class Benchmark(unittest.TestCase):
    def test_known_error(self):
        rows = []
        for mode in ["webcam_only", "realsense_only", "sensor_fusion"]:
            for i in range(20):
                for rep in range(3):
                    x = -0.5 + i * 0.01
                    obj = dict(
                        x=x + 0.003, y=0.004, z=0.05, yaw=-pi / 2 + 0.01, yaw_valid=True
                    )
                    p = dict(
                        source=mode,
                        state="ok",
                        timestamp=1.0,
                        received=1.1,
                        objects=[] if rep == 2 else [obj],
                    )
                    rows.append(dict(id=str(i), gt=[x, 0.0, 0.05, pi / 2], packet=p))
        text = io.StringIO()
        with redirect_stdout(text):
            report(rows)
        out = text.getvalue()
        self.assertEqual(out.count("positions 20 success 0.666"), 3)
        self.assertEqual(out.count("MAE [0.003 0.004 0.    0.005 0.005]"), 3)
        values = [
            float(line.split()[-2])
            for line in out.splitlines()
            if line.startswith("abs_yaw_rad")
        ]
        self.assertEqual(len(values), 3)
        for value in values:
            self.assertAlmostEqual(value, 0.01)
