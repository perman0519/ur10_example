"""One stationary object per scene. Ground truth is top centre in base."""

import argparse, json, time, csv
from collections import defaultdict
import numpy as np


def record(a):
    import rclpy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("fusion_benchmark")
    rows = []

    def callback(msg):
        p = json.loads(msg.data)
        if p["source"] == a.mode:
            p["received"] = time.time()
            rows.append(p)

    node.create_subscription(String, "/fusion/result", callback, 1)
    truth = {r["id"]: r for r in csv.DictReader(open(a.truth))}
    gt = [float(truth[a.id][k]) for k in ("x", "y", "z", "yaw")]
    with open(a.file, "a") as f:
        for _ in range(a.n):
            rows.clear()
            deadline = time.monotonic() + a.timeout
            while not rows and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.2)
            p = rows[-1] if rows else dict(source=a.mode, objects=[], state="timeout")
            print(json.dumps(dict(id=a.id, gt=gt, packet=p)), file=f, flush=True)


def report(rows):
    modes = defaultdict(list)
    for r in rows:
        modes[r["packet"]["source"]].append(r)
    for mode, batch in modes.items():
        metrics = defaultdict(list)
        positions = defaultdict(list)
        errors = []
        for r in batch:
            p = r["packet"]
            for key in ("cpu", "gpu", "memory", "fps"):
                if p.get(key) is not None:
                    metrics[key].append(p[key])
            if p["state"] == "ok":
                metrics["latency_s"].append(p["received"] - p["timestamp"])
            if p["state"] != "ok" or len(p["objects"]) != 1:
                continue
            o = p["objects"][0]
            e = np.array([o[k] for k in ("x", "y", "z", "yaw")]) - r["gt"]
            e[3] = (e[3] + np.pi / 2) % np.pi - np.pi / 2
            errors.append(e[:3])
            positions[r["id"]].append(e[:3])
            if o["yaw_valid"]:
                metrics["abs_yaw_rad"].append(abs(e[3]))
        print(
            mode,
            "attempts",
            len(batch),
            "positions",
            len(set(r["id"] for r in batch)),
            "success",
            len(errors) / len(batch),
            "verified",
            sum(bool(r["packet"].get("calibration_valid")) for r in batch) / len(batch),
        )
        for k, v in metrics.items():
            print(k, "n mean p95", len(v), np.mean(v), np.percentile(v, 95))
        if not errors:
            continue
        e = np.array(errors)
        print("bias XYZ", e.mean(0))
        v = np.c_[abs(e), np.linalg.norm(e[:, :2], axis=1), np.linalg.norm(e, axis=1)]
        print("X Y Z XY XYZ (m)")
        for name, x in [
            ("MAE", v.mean(0)),
            ("RMSE", np.sqrt((v * v).mean(0))),
            ("max", v.max(0)),
            ("P95", np.percentile(v, 95, axis=0)),
        ]:
            print(name, x)
        std = [np.std(x, axis=0, ddof=1) for x in positions.values() if len(x) > 1]
        if std:
            print("repeat std XYZ mean/max", np.mean(std, 0), np.max(std, 0))
        for k, x in positions.items():
            print(k, len(x), "bias", np.mean(x, 0))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--truth")
    ap.add_argument("--id")
    ap.add_argument(
        "--mode", choices=["webcam_only", "realsense_only", "sensor_fusion"]
    )
    ap.add_argument("-n", type=int, default=30)
    ap.add_argument("--timeout", type=float, default=3.0)
    a = ap.parse_args()
    if a.truth:
        if not a.id or not a.mode:
            ap.error("--id and --mode required")
        record(a)
    else:
        report(map(json.loads, open(a.file)))
