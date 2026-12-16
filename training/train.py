"""Teach YOLO the objects of this table, starting from the COCO weights.

    python training/train.py out/dataset/yolo            # Mac: GPU (mps); result models/yolo/table-seg.pt
"""
import argparse
import shutil
from pathlib import Path

from ultralytics import YOLO

ROOT = Path(__file__).resolve().parent.parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data", type=Path)
    ap.add_argument("--epochs", type=int, default=6)
    ap.add_argument("--device", default="mps")
    ap.add_argument("--base", default=str(ROOT / "models" / "yolo" / "yolo11s-seg.pt"))
    a = ap.parse_args()
    model = YOLO(a.base)
    model.train(data=str((a.data / "data.yaml").resolve()), epochs=a.epochs, imgsz=640, batch=16, device=a.device,
                project=str((a.data.parent / "runs").resolve()), name="table", exist_ok=True, workers=4, seed=0,
                freeze=10, degrees=20, translate=0.15, scale=0.4, flipud=0.2, fliplr=0.5, hsv_h=0.02, hsv_s=0.5,
                hsv_v=0.45, mosaic=0.6, close_mosaic=2, copy_paste=0.2, plots=False, amp=False)
    best = a.data.parent / "runs" / "table" / "weights" / "best.pt"
    shutil.copy(best, ROOT / "models" / "yolo" / "table-seg.pt")
    print("->", ROOT / "models" / "yolo" / "table-seg.pt")


if __name__ == "__main__":
    main()
