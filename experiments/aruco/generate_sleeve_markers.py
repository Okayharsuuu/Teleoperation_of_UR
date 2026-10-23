#!/usr/bin/env python3
"""generate_sleeve_markers.py

Print-ready ArUco markers for the octagonal sleeve on the probe, plus a
set for the workspace (table) reference.

  sleeve markers : IDs 0-7, one per octagon face
  table markers  : IDs 20-23, placed around the work area

Each marker is saved as its own PNG with a white quiet-zone border, and
an A4 sheet at 300 dpi is saved with all of them laid out at the
physical size you ask for.

    python3 generate_sleeve_markers.py --face-mm 22 --table-mm 60

Measure one octagon face of the printed sleeve and pass its width as
--face-mm, minus a millimetre or two of margin.
"""

import argparse
import os

import cv2
import numpy as np

DICT = cv2.aruco.DICT_4X4_50     # small dictionary: large cells, robust at distance
SLEEVE_IDS = list(range(0, 8))
TABLE_IDS = [20, 21, 22, 23]
DPI = 300
A4_PX = (int(210 / 25.4 * DPI), int(297 / 25.4 * DPI))   # (w, h)


def get_dictionary():
    return cv2.aruco.getPredefinedDictionary(DICT)


def marker_image(marker_id, side_px):
    d = get_dictionary()
    if hasattr(cv2.aruco, "generateImageMarker"):        # OpenCV >= 4.7
        img = cv2.aruco.generateImageMarker(d, marker_id, side_px)
    else:                                                # older OpenCV
        img = cv2.aruco.drawMarker(d, marker_id, side_px)
    border = max(2, side_px // 8)                        # quiet zone
    return cv2.copyMakeBorder(img, border, border, border, border,
                              cv2.BORDER_CONSTANT, value=255)


def mm_to_px(mm):
    return int(round(mm / 25.4 * DPI))


def build_sheet(items):
    """items: list of (label, image). Simple left-to-right, top-to-bottom flow."""
    w, h = A4_PX
    sheet = np.full((h, w), 255, np.uint8)
    margin, gap = mm_to_px(10), mm_to_px(6)
    x, y, row_h = margin, margin, 0
    for label, img in items:
        if img is None:              # group break: start a new row
            if x > margin:
                x, y, row_h = margin, y + row_h + gap + mm_to_px(5), 0
            continue
        ih, iw = img.shape
        if x + iw > w - margin:
            x, y, row_h = margin, y + row_h + gap + mm_to_px(5), 0
        if y + ih > h - margin:
            raise SystemExit("Markers do not fit on one A4 sheet. Use smaller sizes.")
        sheet[y:y + ih, x:x + iw] = img
        cv2.putText(sheet, label, (x, y + ih + mm_to_px(4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, 0, 2)
        x += iw + gap
        row_h = max(row_h, ih)
    return sheet


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--face-mm", type=float, default=22.0, help="sleeve marker side")
    ap.add_argument("--table-mm", type=float, default=60.0, help="table marker side")
    ap.add_argument("--out", default="markers")
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    items = []
    for mid in SLEEVE_IDS:
        img = marker_image(mid, mm_to_px(args.face_mm))
        cv2.imwrite(os.path.join(args.out, f"sleeve_{mid:02d}.png"), img)
        items.append((f"S{mid}", img))
    items.append(("", None))
    for mid in TABLE_IDS:
        img = marker_image(mid, mm_to_px(args.table_mm))
        cv2.imwrite(os.path.join(args.out, f"table_{mid:02d}.png"), img)
        items.append((f"T{mid}", img))

    sheet = build_sheet(items)
    path = os.path.join(args.out, "print_sheet_A4_300dpi.png")
    cv2.imwrite(path, sheet)
    print(f"Wrote {len(SLEEVE_IDS) + len(TABLE_IDS)} markers and {path}")
    print("Print at 100% scale (no 'fit to page'), then measure one marker to check its size.")


if __name__ == "__main__":
    main()
