#!/usr/bin/env python3
"""Generate printable AprilTag (tag36h11) PDFs and a ChArUco calibration board.

    python3 tools/make_tags.py --out tags/

Outputs (all exact physical size, 300 dpi; print at 100% / "actual size"):
  pad_plus_800mm.pdf         FINAL landing pad (agreed with mech): ID 0 = 360 mm in the centre (touchdown
                             point), IDs 1-4 = 100 mm at N/E/S/W, centres 330 mm out. 800 x 800 mm, print shop
  pad_layout_600x450mm.pdf   older two-tag pad, kept for bench tests
                             -> print-shop / plotter size, mount on a rigid flat board
  pad_tag0_160mm_letter.pdf  ID 0 at 160 mm on US Letter, for bench tests
  tags_100mm_letter.pdf      IDs 2-5 at 100 mm, two per page
  tags_50mm_letter.pdf       IDs 6-17 at 50 mm, six per page
  charuco_5x7_30mm_letter.pdf  camera calibration board (DICT_5X5_100, 30 mm squares)

"Tag size" = edge of the BLACK square (what pose estimation needs), not the white margin.
"""
import argparse
import os

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

DPI = 300
LETTER = (int(8.5 * DPI), int(11 * DPI))
TAG_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
CALIB_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)


def mm2px(mm):
    return int(round(mm / 25.4 * DPI))


def px2mm(px):
    return px * 25.4 / DPI


def font(size_px):
    for path in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
                 "/System/Library/Fonts/Supplemental/Arial.ttf"):
        if os.path.exists(path):
            return ImageFont.truetype(path, size_px)
    return ImageFont.load_default()


def tag_image(tag_id, black_mm):
    """Black square of ~black_mm, sized to a whole number of 8 cells (6 data + border)."""
    px = max(8, round(mm2px(black_mm) / 8) * 8)
    if hasattr(cv2.aruco, "generateImageMarker"):
        img = cv2.aruco.generateImageMarker(TAG_DICT, tag_id, px, borderBits=1)
    else:  # OpenCV 4.6
        img = cv2.aruco.drawMarker(TAG_DICT, tag_id, px, borderBits=1)
    return Image.fromarray(img), px


def place_tag(page, draw, tag_id, black_mm, cx, cy, label=True):
    img, px = tag_image(tag_id, black_mm)
    x0, y0 = cx - px // 2, cy - px // 2
    page.paste(img, (x0, y0))
    if label:
        f = font(mm2px(3.2))
        draw.text((x0, y0 + px + mm2px(4)),
                  f"tag36h11  ID {tag_id}   black square {px2mm(px):.1f} mm   (print at 100%)",
                  fill=0, font=f)
    return px


def save_pdf(pages, path):
    pages[0].save(path, "PDF", resolution=DPI, save_all=True, append_images=pages[1:])
    print("wrote", path)


def letter_page():
    page = Image.new("L", LETTER, 255)
    return page, ImageDraw.Draw(page)


def make_pad(out):
    """600x450 mm pad. Landing point = centre of ID 1. White border >= 1 tag cell everywhere."""
    w, h = mm2px(600), mm2px(450)
    page = Image.new("L", (w, h), 255)
    d = ImageDraw.Draw(page)
    big_c = (mm2px(240), mm2px(225))        # ID 0 centre, 360 mm -> spans x 60-420, y 45-405
    small_c = (mm2px(510), mm2px(225))      # ID 1 centre, 100 mm = landing point
    place_tag(page, d, 0, 360, *big_c, label=False)
    place_tag(page, d, 1, 100, *small_c, label=False)
    off0 = (px2mm(small_c[0] - big_c[0]), px2mm(small_c[1] - big_c[1]))
    d.text((mm2px(20), mm2px(425)),
           f"Landing pad v1 | ID 0: 360 mm | ID 1: 100 mm | land on ID 1 centre = ID 0 centre + "
           f"({off0[0]:.0f}, {off0[1]:.0f}) mm | print at 100%", fill=0, font=font(mm2px(5)))
    save_pdf([page], os.path.join(out, "pad_layout_600x450mm.pdf"))
    return off0


def make_plus_pad(out):
    """800 x 800 mm plus pattern: ID 0 (360 mm) centre, IDs 1-4 (100 mm) N/E/S/W at 330 mm."""
    w = mm2px(800)
    page = Image.new("L", (w, w), 255)
    d = ImageDraw.Draw(page)
    c = mm2px(400)
    place_tag(page, d, 0, 360, c, c, label=False)
    for tid, (dx, dy) in {1: (0, -330), 2: (330, 0), 3: (0, 330), 4: (-330, 0)}.items():
        place_tag(page, d, tid, 100, c + mm2px(dx), c + mm2px(dy), label=False)
    d.text((mm2px(15), mm2px(780)), "Landing pad v2 | centre ID 0: 360 mm (touchdown) | ID 1 N, 2 E, 3 S, 4 W: 100 mm "
           "at 330 mm | top of page = drone forward | print at 100%", fill=0, font=font(mm2px(6)))
    save_pdf([page], os.path.join(out, "pad_plus_800mm.pdf"))


def make_letter_tags(out):
    page, d = letter_page()
    place_tag(page, d, 0, 160, LETTER[0] // 2, mm2px(110))
    save_pdf([page], os.path.join(out, "pad_tag0_160mm_letter.pdf"))

    pages = []
    for ids in ((2, 3), (4, 5)):
        page, d = letter_page()
        for i, tid in enumerate(ids):
            place_tag(page, d, tid, 100, LETTER[0] // 2, mm2px(70 + i * 135))
        pages.append(page)
    save_pdf(pages, os.path.join(out, "tags_100mm_letter.pdf"))

    pages = []
    ids = list(range(6, 18))
    for p in range(2):
        page, d = letter_page()
        for k, tid in enumerate(ids[p * 6:(p + 1) * 6]):
            col, row = k % 2, k // 2
            place_tag(page, d, tid, 50, mm2px(60 + col * 95), mm2px(50 + row * 85))
        pages.append(page)
    save_pdf(pages, os.path.join(out, "tags_50mm_letter.pdf"))


def make_charuco(out, cols=5, rows=7, square_mm=30.0, marker_mm=22.0):
    sq_px = mm2px(square_mm)
    if hasattr(cv2.aruco, "CharucoBoard") and not hasattr(cv2.aruco, "CharucoBoard_create"):
        board = cv2.aruco.CharucoBoard((cols, rows), square_mm / 1000, marker_mm / 1000, CALIB_DICT)
        img = board.generateImage((cols * sq_px, rows * sq_px), marginSize=0, borderBits=1)
    else:  # OpenCV 4.6
        board = cv2.aruco.CharucoBoard_create(cols, rows, square_mm / 1000, marker_mm / 1000, CALIB_DICT)
        img = board.draw((cols * sq_px, rows * sq_px), marginSize=0, borderBits=1)
    page, d = letter_page()
    x0 = (LETTER[0] - img.shape[1]) // 2
    y0 = mm2px(25)
    page.paste(Image.fromarray(img), (x0, y0))
    d.text((x0, y0 + img.shape[0] + mm2px(5)),
           f"ChArUco {cols}x{rows}, DICT_5X5_100, square {square_mm:.0f} mm, marker {marker_mm:.0f} mm.",
           fill=0, font=font(mm2px(3.5)))
    d.text((x0, y0 + img.shape[0] + mm2px(11)),
           "Print at 100%, measure one square, pass it as --square-mm. Tape flat to a rigid board.",
           fill=0, font=font(mm2px(3.5)))
    save_pdf([page], os.path.join(out, "charuco_5x7_30mm_letter.pdf"))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="tags")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    make_plus_pad(args.out)
    off0 = make_pad(args.out)
    make_letter_tags(args.out)
    make_charuco(args.out)
    print(f"landing point (ID 1 centre) relative to ID 0 centre: {off0} mm (x right, y down)")
