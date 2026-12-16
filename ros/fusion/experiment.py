"""Repeat a fixed scene in each mode without starting any robot or UDP sender."""

import argparse
import csv
import json
import signal
import subprocess
import sys
import time
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
MODES = ("webcam_only", "realsense_only", "sensor_fusion")
FIELDS = ("x", "y", "z", "yaw")


def truth(path):
    data = {}
    with path.open(encoding="utf-8-sig") as stream:
        for row in csv.DictReader(stream):
            key = row["id"].strip()
            if not key or key in data:
                raise ValueError("duplicate or empty id")
            data[key] = None
            values = [row[k].strip() for k in FIELDS]
            if not any(values):
                continue
            if not all(values):
                raise ValueError(f"{key} incomplete measurement")
            p = list(map(float, values))
            if not np.isfinite(p).all() or p[2] <= 0:
                raise ValueError(f"{key} invalid measurement")
            data[key] = p
    return data


def collect(args):
    import rclpy
    from std_msgs.msg import String

    gt = truth(args.truth)[args.id] if args.truth else None
    if args.truth and gt is None:
        raise ValueError("empty ground truth row")
    if not args.id.isalnum() or args.n < 2:
        raise ValueError("use alphanumeric ID and n>=2")
    cfg = json.loads((HERE / "setup.json").read_text())
    if gt is not None:
        if not cfg["checks"]:
            raise ValueError("independent checks required for accuracy run")
        lo, hi = cfg["roi"]
        if not (np.all(np.array(lo) <= gt[:3]) and np.all(np.array(hi) >= gt[:3])):
            raise ValueError("ground truth outside ROI, check metres")
    args.folder.mkdir(exist_ok=True, parents=True)
    rclpy.init()
    listener = rclpy.create_node("static_scene_recorder")
    inbox = []

    def receive(msg):
        p = json.loads(msg.data)
        p["received"] = time.time()
        inbox.append(p)

    listener.create_subscription(String, "/fusion/result", receive, 1)
    try:
        for mode in MODES:
            path = args.folder / f"{args.id}_{mode}.jsonl"
            if path.exists():
                raise FileExistsError(path)
            inbox.clear()
            cmd = [sys.executable, str(HERE / "node.py"), mode, "--device", args.device]
            with path.with_suffix(".log").open("w") as log:
                proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
                try:
                    deadline = time.monotonic() + args.warmup
                    attempts = 0
                    ready = False
                    with path.open("x") as output:
                        while attempts < args.n:
                            if proc.poll() is not None:
                                raise RuntimeError(f"node stopped, see {log.name}")
                            rclpy.spin_once(listener, timeout_sec=0.2)
                            p = inbox.pop() if inbox else None
                            if p and p["source"] != mode:
                                p = None
                            if p is None and time.monotonic() < deadline:
                                continue
                            if p is None:
                                p = dict(source=mode, state="timeout", objects=[])
                            print(
                                json.dumps(
                                    dict(id=args.id, gt=gt, packet=p, warmup=not ready)
                                ),
                                file=output,
                                flush=True,
                            )
                            if not ready:
                                ready = p["state"] == "ok" and (
                                    gt is None or p.get("calibration_valid")
                                )
                                if not ready:
                                    if time.monotonic() >= deadline:
                                        print(
                                            f"{mode} not ready, inspect {path}",
                                            flush=True,
                                        )
                                        break
                                    continue
                            else:
                                attempts += 1
                            deadline = time.monotonic() + 3
                    print(mode, attempts, path, flush=True)
                finally:
                    if proc.poll() is None:
                        proc.send_signal(signal.SIGINT)
                    try:
                        proc.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
    finally:
        listener.destroy_node()
        rclpy.shutdown()


def summarize(rows):
    groups = defaultdict(list)
    warmup = {}
    refs = {}
    for r in rows:
        if r.get("warmup"):
            warmup[r["id"], r["packet"]["source"]] = r["packet"]
            continue
        key = r["id"]
        if refs.setdefault(key, r.get("gt")) != r.get("gt"):
            raise ValueError("inconsistent ground truth")
        groups[key, r["packet"]["source"]].append(r["packet"])
    result = []
    for (key, mode), batch in sorted(groups.items()):
        good = [p for p in batch if p["state"] == "ok"]
        single = [p for p in good if len(p["objects"]) == 1]
        verified = [
            p
            for p in single
            if p.get("calibration_valid") is True
            and p["objects"][0].get("calibration_valid") is True
        ]
        gt = refs[key]
        selected = verified if gt is not None else single
        out = dict(
            id=key,
            mode=mode,
            attempts=len(batch),
            processed=len(good),
            single=len(single),
            multiple=sum(len(p["objects"]) > 1 for p in good),
            verified=len(verified),
            detection_rate=len(single) / len(batch),
            verified_rate=len(verified) / len(batch),
            states=dict(Counter(p["state"] for p in batch)),
        )
        for k in ("cpu", "gpu", "memory", "fps", "skew", "latency", "end_to_end"):
            vals = [
                p["received"] - p["timestamp"] if k == "end_to_end" else p.get(k)
                for p in good
            ]
            vals = [x for x in vals if x is not None]
            if vals:
                out[k + "_median"] = float(np.median(vals))
                out[k + "_p95"] = float(np.percentile(vals, 95))
        objects = [p["objects"][0] for p in selected]
        out["classes"] = dict(Counter(o["name"] for o in objects))
        if len(out["classes"]) == 1 and len(objects) >= 2:
            a = np.array([[o[k] for k in FIELDS] for o in objects])
            out["mean_xyz"] = a[:, :3].mean(0).tolist()
            out["repeat_std_xyz"] = a[:, :3].std(0, ddof=1).tolist()
            if gt is not None:
                e = a - gt
                distances = np.c_[
                    abs(e[:, :3]),
                    np.linalg.norm(e[:, :2], axis=1),
                    np.linalg.norm(e[:, :3], axis=1),
                ]
                out["bias_xyz"] = e[:, :3].mean(0).tolist()
                out["mae"] = distances.mean(0).tolist()
                out["rmse"] = np.sqrt((distances**2).mean(0)).tolist()
                out["max"] = distances.max(0).tolist()
                out["p95"] = np.percentile(distances, 95, axis=0).tolist()
                yaw = e[[o["yaw_valid"] for o in objects], 3]
                if yaw.size:
                    out["yaw_mae_rad"] = float(
                        np.mean(abs((yaw + np.pi / 2) % np.pi - np.pi / 2))
                    )
        result.append(out)
    common = []
    for key in refs:
        items = {r["mode"]: r for r in result if r["id"] == key and "mae" in r}
        if (
            set(items) == set(MODES)
            and len({r["attempts"] for r in items.values()}) == 1
        ):
            common.append(key)
    summary = dict(
        unmeasured=[
            dict(id=k[0], mode=k[1], state=v["state"], calibration=v.get("calibration"))
            for k, v in warmup.items()
            if k not in groups
        ],
        positions=result,
        matched_ids=sorted(common),
        matched_count=len(common),
    )
    if common:
        summary["mean_position_mae"] = {
            mode: np.mean(
                [r["mae"] for r in result if r["id"] in common and r["mode"] == mode],
                axis=0,
            ).tolist()
            for mode in MODES
        }
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("--id")
    parser.add_argument("--truth", type=Path)
    parser.add_argument("-n", type=int, default=30)
    parser.add_argument("--device", default="0")
    parser.add_argument("--warmup", type=float, default=60)
    args = parser.parse_args()
    if args.id:
        collect(args)
    else:
        paths = sorted(args.folder.glob("*.jsonl"))
        if not paths:
            parser.error("no jsonl files")
        report = summarize(
            json.loads(line) for path in paths for line in path.read_text().splitlines()
        )
        print(json.dumps(report, indent=2, allow_nan=False))
