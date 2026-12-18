"""Printable calibration targets (A4 PDFs, true scale at 300 dpi).

    uv run --with opencv-python-headless --with pillow python scripts/camera/make_boards.py

Outputs in output/print/:
  charuco_screen.png  camera calibration board to show full screen on a
                      laptop/tablet (no ink; measure one square with a ruler)
  charuco_a4.pdf      the same board to print, if preferred
  markers_a4.pdf      2 movement-calibration markers (ArUco 4x4, 100 mm) on
                      one page; IDs chosen for the fewest black cells
  landmarks_a4.pdf    6 more (ids 24 32 5 9 45 46), 2 per page, to stick
                      around the room as map landmarks

Print at 100 % / "actual size" (no "fit to page"); draft / toner-saving
mode is fine. Check the 100 mm scale bar with a ruler: the measured sizes
go into the calibration.
"""

from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

DPI = 300
A4_MM = (210, 297)
OUT = Path("output/print")

# Camera calibration board.
CHARUCO_SQUARES = (5, 7)  # columns, rows
CHARUCO_SQUARE_MM = 35.0
CHARUCO_MARKER_MM = 26.0
CHARUCO_DICT = cv2.aruco.DICT_5X5_100

# Movement-calibration markers: 4x4 bits are easier to read far away and in
# dim light; a separate dictionary from the calibration board.
MARKER_MM = 100.0
MARKER_IDS = [8, 19]  # the lightest markers of the dictionary (4 and 5 black bits of 16)
# Landmarks placed around the room for the map: the next lightest (5-6 bits).
LANDMARK_IDS = [24, 32, 5, 9, 45, 46]
MARKER_DICT = cv2.aruco.DICT_4X4_50


def px(mm: float) -> int:
    return round(mm / 25.4 * DPI)


def page() -> Image.Image:
    return Image.new("L", (px(A4_MM[0]), px(A4_MM[1])), 255)


def font(size_mm: float):
    try:
        return ImageFont.truetype("DejaVuSans.ttf", px(size_mm))
    except OSError:
        return ImageFont.load_default()


def scale_bar(img: Image.Image, x_mm: float, y_mm: float) -> None:
    draw = ImageDraw.Draw(img)
    x0, y0 = px(x_mm), px(y_mm)
    draw.rectangle([x0, y0, x0 + px(100), y0 + px(2)], fill=0)
    for tick in range(0, 101, 10):
        draw.line([x0 + px(tick), y0, x0 + px(tick), y0 - px(3 if tick % 50 else 5)], fill=0, width=3)
    draw.text((x0 + px(102), y0 - px(2.5)), "100 mm: check with a ruler", fill=0, font=font(3))


def charuco_board():
    return cv2.aruco.CharucoBoard(
        CHARUCO_SQUARES,
        CHARUCO_SQUARE_MM / 1000,
        CHARUCO_MARKER_MM / 1000,
        cv2.aruco.getPredefinedDictionary(CHARUCO_DICT),
    )


def charuco_screen(size=(2560, 1600)) -> Image.Image:
    """Landscape board filling a screen; the real square size is measured
    on the screen with a ruler. A white margin helps the detection."""
    board = cv2.aruco.CharucoBoard(
        (CHARUCO_SQUARES[1], CHARUCO_SQUARES[0]),  # 7x5, landscape
        CHARUCO_SQUARE_MM / 1000,
        CHARUCO_MARKER_MM / 1000,
        cv2.aruco.getPredefinedDictionary(CHARUCO_DICT),
    )
    w, h = size
    square = min((w - 160) // 7, (h - 160) // 5)
    img = board.generateImage((square * 7, square * 5), marginSize=0, borderBits=1)
    screen = Image.new("L", size, 255)
    screen.paste(Image.fromarray(img), ((w - square * 7) // 2, (h - square * 5) // 2))
    return screen


def charuco_page() -> Image.Image:
    board = charuco_board()
    w_mm = CHARUCO_SQUARES[0] * CHARUCO_SQUARE_MM
    h_mm = CHARUCO_SQUARES[1] * CHARUCO_SQUARE_MM
    board_img = board.generateImage((px(w_mm), px(h_mm)), marginSize=0, borderBits=1)
    img = page()
    x_mm, y_mm = (A4_MM[0] - w_mm) / 2, 14
    img.paste(Image.fromarray(board_img), (px(x_mm), px(y_mm)))
    draw = ImageDraw.Draw(img)
    draw.text(
        (px(x_mm), px(y_mm + h_mm + 4)),
        f"pyrobot camera calibration - ChArUco {CHARUCO_SQUARES[0]}x{CHARUCO_SQUARES[1]}, "
        f"square {CHARUCO_SQUARE_MM:g} mm, marker {CHARUCO_MARKER_MM:g} mm, DICT_5X5_100",
        fill=0,
        font=font(3),
    )
    scale_bar(img, x_mm, y_mm + h_mm + 14)
    return img


def markers_page(marker_ids: list[int]) -> Image.Image:
    """Markers stacked on one page; cut along the dashed lines, keeping a
    white border of at least 1 cm around each black square."""
    dictionary = cv2.aruco.getPredefinedDictionary(MARKER_DICT)
    img = page()
    draw = ImageDraw.Draw(img)
    x_mm = (A4_MM[0] - MARKER_MM) / 2
    slot_mm = A4_MM[1] / len(marker_ids)
    for k, marker_id in enumerate(marker_ids):
        top = k * slot_mm
        y_mm = top + 18
        marker = cv2.aruco.generateImageMarker(dictionary, marker_id, px(MARKER_MM))
        img.paste(Image.fromarray(marker), (px(x_mm), px(y_mm)))
        draw.text((px(x_mm), px(y_mm - 9)), f"marker {marker_id}", fill=0, font=font(5))
        draw.text(
            (px(x_mm), px(y_mm + MARKER_MM + 4)),
            f"ArUco DICT_4X4_50 id {marker_id}, black square {MARKER_MM:g} mm",
            fill=0,
            font=font(3),
        )
        scale_bar(img, x_mm, y_mm + MARKER_MM + 14)
        if k:  # dashed cut line between markers
            for x in range(0, px(A4_MM[0]), px(6)):
                draw.line([x, px(top), x + px(3), px(top)], fill=128, width=2)
    return img


def save_pdf(pages: list[Image.Image], path: Path) -> None:
    pages[0].save(path, "PDF", resolution=DPI, save_all=True, append_images=pages[1:])
    print(f"wrote {path}")


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    for old in OUT.glob("*"):
        old.unlink()
    charuco_screen().save(OUT / "charuco_screen.png")
    print(f"wrote {OUT / 'charuco_screen.png'}")
    save_pdf([charuco_page()], OUT / "charuco_a4.pdf")
    save_pdf([markers_page(MARKER_IDS)], OUT / "markers_a4.pdf")
    save_pdf(
        [markers_page(LANDMARK_IDS[k : k + 2]) for k in range(0, len(LANDMARK_IDS), 2)],
        OUT / "landmarks_a4.pdf",
    )
