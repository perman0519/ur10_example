"""Print sheet of ArUco markers (A4, 300 dpi PDF). Print at 100 % / "actual size", NOT "fit to page".

    python tools/make_aruco_sheet.py            -> docs/aruco_markers_A4.pdf

Page 1: four 80 mm markers, id 0-3   (table reference points for camera <-> robot calibration)
Page 2: six 50 mm markers,  id 10-15 (stick on objects to pick)
Each page has a 100 mm ruler: measure it after printing; if it is not 100 mm the printer scaled it.
Dictionary: DICT_4X4_50.
"""
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

DPI = 300
MM = DPI / 25.4
A4 = (round(210 * MM), round(297 * MM))
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
OUT = Path(__file__).resolve().parent.parent / "docs" / "aruco_markers_A4.pdf"


def font(px):
    for f in ["/System/Library/Fonts/Helvetica.ttc", "/System/Library/Fonts/Supplemental/Arial.ttf"]:
        try:
            return ImageFont.truetype(f, px)
        except OSError:
            pass
    return ImageFont.load_default()


def page(ids, size_mm, cols, title):
    img = Image.new("L", A4, 255)
    d = ImageDraw.Draw(img)
    d.text((round(15 * MM), round(10 * MM)), title, fill=0, font=font(round(5 * MM)))
    side = round(size_mm * MM)
    rows = (len(ids) + cols - 1) // cols
    gap_x = (A4[0] - cols * side) / (cols + 1)
    top = 30 * MM
    gap_y = (A4[1] - top - 40 * MM - rows * side) / (rows + 1)
    for k, mid in enumerate(ids):
        r, c = divmod(k, cols)
        x = round(gap_x + c * (side + gap_x))
        y = round(top + gap_y + r * (side + gap_y))
        m = cv2.aruco.generateImageMarker(DICT, mid, side)  # includes the black border
        img.paste(Image.fromarray(m), (x, y))
        # cut guide 5 mm around (white quiet zone is needed for detection)
        q = round(5 * MM)
        d.rectangle([x - q, y - q, x + side + q, y + side + q], outline=170, width=2)
        d.text((x, y + side + q + 8), f"id {mid}   {size_mm} mm", fill=0, font=font(round(3.5 * MM)))
    # 100 mm ruler
    x0, y0 = round(15 * MM), A4[1] - round(20 * MM)
    d.line([x0, y0, x0 + round(100 * MM), y0], fill=0, width=4)
    for i in range(11):
        h = round((4 if i % 5 == 0 else 2) * MM)
        xi = x0 + round(i * 10 * MM)
        d.line([xi, y0, xi, y0 - h], fill=0, width=3)
    d.text((x0 + round(105 * MM), y0 - round(4 * MM)), "100 mm: check after printing", fill=0,
           font=font(round(3.5 * MM)))
    return img.convert("RGB")


def main():
    p1 = page([0, 1, 2, 3], 80, 2, "ArUco DICT_4X4_50 - table reference markers (80 mm)")
    p2 = page([10, 11, 12, 13, 14, 15], 50, 2, "ArUco DICT_4X4_50 - object markers (50 mm)")
    OUT.parent.mkdir(exist_ok=True)
    p1.save(OUT, save_all=True, append_images=[p2], resolution=DPI)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
