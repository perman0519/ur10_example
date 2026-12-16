"""Smoke test using the example bundled with Ultralytics."""

import argparse
from pathlib import Path
import torch
import torchvision
import ultralytics
from ultralytics.utils import ASSETS

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", default="0")
    args = ap.parse_args()
    print(
        torch.__version__, torchvision.__version__, ultralytics.__version__, flush=True
    )
    if args.device == "0":
        print(
            torch.cuda.get_device_name(0),
            torch.cuda.get_device_capability(),
            torch.cuda.get_arch_list(),
            flush=True,
        )
    weights = Path(__file__).resolve().parents[2] / "models/yolo/yolo11s-seg.pt"
    model = ultralytics.YOLO(weights)
    for _ in range(2):
        r = model.predict(
            ASSETS / "bus.jpg", device=args.device, imgsz=640, retina_masks=True
        )[0]
        if r.masks is None:
            raise RuntimeError("Expected segmentation masks on example")
        print(len(r.masks), r.masks.data.device, r.speed, flush=True)
