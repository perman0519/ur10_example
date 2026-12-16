"""YOLO weights (.pt) -> TorchScript for the C++ classifier (ros2_ws/src/ur10_classifier).

    .venv-fusion/bin/python training/export.py models/yolo/table-seg.pt      # on the Jetson; writes table-seg.torchscript

Export on the computer and device that runs the classifier: the file remembers the device.
"""
import argparse
from pathlib import Path

from ultralytics import YOLO

ap = argparse.ArgumentParser()
ap.add_argument("weights", type=Path)
ap.add_argument("--device", default="0", help="GPU number or cpu")
args = ap.parse_args()
print("->", YOLO(args.weights).export(format="torchscript", imgsz=640, dynamic=True, device=args.device))
