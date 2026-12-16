import tempfile
import unittest
from pathlib import Path
from math import pi
from experiment import MODES, truth, summarize


def sample(i, mode, verified=True):
    x = -0.5 + 0.01 * i
    return dict(
        id=str(i),
        gt=[x, 0, 0.03, pi / 2],
        packet=dict(
            source=mode,
            state="ok",
            timestamp=1.0,
            received=1.1,
            calibration_valid=verified,
            objects=[
                dict(
                    x=x + 0.003,
                    y=0.004,
                    z=0.03,
                    yaw=-pi / 2 + 0.01,
                    name="mouse",
                    yaw_valid=True,
                    calibration_valid=verified,
                )
            ],
        ),
    )


class Experiment(unittest.TestCase):
    def test_matched(self):
        rows = [sample(i, mode) for i in range(20) for mode in MODES for _ in range(3)]
        result = summarize(rows)
        self.assertEqual(result["matched_count"], 20)
        for mode in MODES:
            self.assertAlmostEqual(result["mean_position_mae"][mode][3], 0.005)
        self.assertAlmostEqual(result["positions"][0]["yaw_mae_rad"], 0.01)
        self.assertEqual(summarize(rows[:-1])["matched_count"], 19)
        rows[0]["gt"][1] = 0.33
        with self.assertRaises(ValueError):
            summarize(rows)

    def test_no_truth_or_no_calibration(self):
        rows = [sample(1, MODES[0], False) for _ in range(3)]
        rows[0]["warmup"] = True
        item = summarize(rows)["positions"][0]
        self.assertEqual(item["attempts"], 2)
        self.assertNotIn("mae", item)
        for row in rows:
            row["gt"] = None
        item = summarize(rows)["positions"][0]
        self.assertIn("repeat_std_xyz", item)
        self.assertNotIn("mae", item)
        rows[1]["packet"]["objects"] *= 2
        self.assertEqual(summarize(rows)["positions"][0]["multiple"], 1)

    def test_csv(self):
        self.assertEqual(len(truth(Path(__file__).with_name("truth.template.csv"))), 20)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "truth.csv"
            for data in ["A,1,1,1,0\nA,2,2,2,0", "A,,0,0,1", "A,nan,0,1,0"]:
                path.write_text("id,x,y,z,yaw\n" + data)
                with self.assertRaises(ValueError):
                    truth(path)

    def test_unmeasured(self):
        row = sample(1, MODES[0])
        row["warmup"] = True
        out = summarize([row])
        self.assertFalse(out["positions"])
        self.assertEqual(out["unmeasured"][0]["mode"], MODES[0])
