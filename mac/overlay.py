"""Text panels for the MuJoCo viewer, drawn as images.

viewer.set_texts draws every character as a separate GPU job on macOS: 400 characters cut the viewer from
about 45 to 16 frames/s. An image costs one draw call whatever it contains.
"""
import textwrap

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

FONTS = ("/System/Library/Fonts/Menlo.ttc", "DejaVuSansMono.ttf")
MAX_LINE = 80
PAD, GAP = 10, 12  # px
GRID = mujoco.mjtGridPos


def load_font(size):
    for name in FONTS:
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()


class Overlay:
    def __init__(self):
        self.shown = None
        self.size, self.font = 0, None
        self.images = {}  # (left text, right text) -> image of the panels on screen

    def panel(self, left, right):
        """Two text columns, long lines of the right one wrapped."""
        rows = []
        for a, b in zip(*self.pad(left.split("\n"), right.split("\n"))):
            lines = [b] if len(b) <= MAX_LINE else textwrap.wrap(b, MAX_LINE)
            rows += zip([a] + [""] * (len(lines) - 1), lines)
        advance = self.font.getlength("M")
        height = round(self.size * 1.3)
        first = round(advance * (max(len(a) for a, _ in rows) + 2))
        width = first + round(advance * max(len(b) for _, b in rows)) + 2 * PAD
        img = Image.new("RGB", (width, height * len(rows) + 2 * PAD), (24, 28, 34))
        draw = ImageDraw.Draw(img)
        for i, (a, b) in enumerate(rows):
            y = PAD + i * height
            draw.text((PAD, y), a, (150, 165, 180), self.font)
            draw.text((PAD + first, y), b, (255, 120, 110) if "E-STOP" in b else (240, 240, 240), self.font)
        return np.asarray(img)

    @staticmethod
    def pad(a, b):
        n = max(len(a), len(b))
        return a + [""] * (n - len(a)), b + [""] * (n - len(b))

    def show(self, viewer, texts):
        """texts: [(ignored font, mjtGridPos, left column, right column)] as for viewer.set_texts."""
        vp = viewer.viewport
        if vp is None or vp.width < 100:
            return
        key = (vp.left, vp.bottom, vp.width, vp.height, [t[1:] for t in texts])
        if key == self.shown:
            return
        size = max(12, round(vp.height / 52))
        if size != self.size:
            self.size, self.font, self.images = size, load_font(size), {}
        images, out, top = {}, [], []
        for _, pos, left, right in texts:
            img = images[left, right] = self.images.get((left, right), None)
            if img is None:
                img = images[left, right] = self.panel(left.rstrip("\n"), right.rstrip("\n"))
            img = img[:vp.height - 2 * GAP, :vp.width - 2 * GAP]
            h, w = img.shape[:2]
            x = vp.width - w - GAP if pos in (GRID.mjGRID_TOPRIGHT, GRID.mjGRID_BOTTOMRIGHT) else GAP
            y = GAP if pos in (GRID.mjGRID_BOTTOMLEFT, GRID.mjGRID_BOTTOMRIGHT) else vp.height - h - GAP
            if pos in (GRID.mjGRID_TOPLEFT, GRID.mjGRID_TOPRIGHT):  # narrow window: stack instead of overlapping
                y = min([y] + [b - h - GAP for a, b, c in top if x < a + c + GAP and a < x + w + GAP])
                y = max(y, 0)
                top.append((x, y, w))
            out.append((mujoco.MjrRect(vp.left + x, vp.bottom + y, w, h), img))
        viewer.set_images(out)
        self.shown, self.images = key, images
