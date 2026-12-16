"""ChArUco calibration board on A4 (300 dpi PDF) for camera (lens) calibration.

    python tools/make_charuco_sheet.py      -> docs/charuco_A4.pdf

Print at 100 % ("actual size"), glue/tape it FLAT on cardboard or a clipboard, then measure one square:
if it is not 25.0 mm, pass the measured value to mac/ or linux/calibrate_camera.py --square.
Board: 7 x 10 squares, 25 mm squares, 18 mm markers, DICT_5X5_100 (different dictionary from the
4x4 object/table markers, so the two never get confused).
"""
from pathlib import Path

import cv2
from PIL import Image, ImageDraw, ImageFont

DPI = 300
MM = DPI / 25.4
A4 = (round(210 * MM), round(297 * MM))
COLS, ROWS, SQUARE_MM, MARKER_MM = 7, 10, 25.0, 18.0
OUT = Path(__file__).resolve().parent.parent / "docs" / "charuco_A4.pdf"


def board():
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
    return cv2.aruco.CharucoBoard((COLS, ROWS), SQUARE_MM / 1000, MARKER_MM / 1000, d)


def main():
    w, h = round(COLS * SQUARE_MM * MM), round(ROWS * SQUARE_MM * MM)
    img = board().generateImage((w, h), marginSize=0, borderBits=1)
    page = Image.new("L", A4, 255)
    x, y = (A4[0] - w) // 2, round(22 * MM)
    page.paste(Image.fromarray(img), (x, y))
    d = ImageDraw.Draw(page)
    try:
        f = ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", round(3.5 * MM))
    except OSError:
        f = ImageFont.load_default()
    d.text((x, round(10 * MM)), f"ChArUco {COLS}x{ROWS}, square {SQUARE_MM:.0f} mm, marker {MARKER_MM:.0f} mm, "
                                f"DICT_5X5_100 - print at 100 %, keep flat", fill=0, font=f)
    # 100 mm ruler under the board
    x0, y0 = x, y + h + round(15 * MM)
    d.line([x0, y0, x0 + round(100 * MM), y0], fill=0, width=4)
    for i in range(11):
        xi = x0 + round(i * 10 * MM)
        d.line([xi, y0, xi, y0 - round((4 if i % 5 == 0 else 2) * MM)], fill=0, width=3)
    d.text((x0 + round(105 * MM), y0 - round(4 * MM)), "100 mm", fill=0, font=f)
    OUT.parent.mkdir(exist_ok=True)
    page.convert("RGB").save(OUT, resolution=DPI)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
