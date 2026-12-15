"""Seamless foliage texture for the green wall -> models/assets/walls/leaves.png

    python tools/make_wall_texture.py
"""
from pathlib import Path

import cv2
import numpy as np

OUT = Path(__file__).resolve().parent.parent / "models" / "assets" / "walls" / "leaves.png"
N = 1024


def leaf(img, rng, x, y, size, angle, color):
    t = np.linspace(0, 1, 14)
    w = 0.23 * np.sin(np.pi * t ** 0.8)
    pts = np.concatenate([np.stack([t, w], 1), np.stack([t, -w], 1)[::-1]]) * size
    c, s = np.cos(angle), np.sin(angle)
    R = np.array([[c, -s], [s, c]])
    for dx in (-N, 0, N):
        for dy in (-N, 0, N):
            o = np.array([x + dx, y + dy])
            if np.any(o < -size) or np.any(o > N + size):
                continue
            cv2.fillPoly(img, [np.int32((pts + [2, 5]) @ R.T + o)], (color * 0.35).tolist(), cv2.LINE_AA)
            cv2.fillPoly(img, [np.int32(pts @ R.T + o)], color.tolist(), cv2.LINE_AA)
            tip = np.int32(R @ [size * 0.95, 0] + o)
            cv2.line(img, np.int32(o).tolist(), tip.tolist(), (color * 1.3).clip(0, 255).tolist(), 1, cv2.LINE_AA)


def main():
    rng = np.random.default_rng(0)
    img = np.full((N, N, 3), (8, 16, 9), np.uint8)
    palette = np.array([[38, 92, 48], [30, 72, 40], [40, 120, 88], [48, 140, 110], [34, 84, 60]], float)  # BGR
    for k in range(2600):
        shade = 0.25 + 0.5 * k / 2600
        x, y = rng.uniform(0, N, 2)
        base, color = rng.uniform(0, 2 * np.pi), palette[rng.integers(len(palette))] * shade
        if rng.random() < 0.2:
            for i in range(9):
                d = np.array([np.cos(base), np.sin(base)]) * i * 11
                for side in (-1, 1):
                    leaf(img, rng, *((np.array([x, y]) + d) % N), 34 - 2 * i, base + side * 1.0, color)
        else:
            leaf(img, rng, x, y, rng.uniform(35, 75), base, color)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(OUT), img)
    print(OUT)


if __name__ == "__main__":
    main()
