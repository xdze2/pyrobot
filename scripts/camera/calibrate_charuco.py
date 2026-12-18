"""Camera calibration from the frames saved by capture_charuco.py.

    uv run --with opencv-python-headless python scripts/camera/calibrate_charuco.py

Writes config/camera_calibration.json (intrinsics for the 800x600 stream).
The square size does not change the intrinsics (it only scales the board
poses), so the screen board does not need to be measured precisely.
"""

import json
import time
from pathlib import Path

import cv2
import numpy as np

FRAMES = Path("output/calib")
OUT = Path("config/camera_calibration.json")
# Printed board: portrait 5 x 7; screen board: landscape 7 x 5.
LAYOUTS = [(5, 7), (7, 5)]
# Nominal sizes; the A4 print came out at ~97 % (35 -> ~34 mm). That does
# not change the intrinsics, only the scale of the board poses.
SQUARE_M, MARKER_M = 0.035, 0.026


def main() -> None:
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
    boards = [cv2.aruco.CharucoBoard(sq, SQUARE_M, MARKER_M, d) for sq in LAYOUTS]
    detectors = [cv2.aruco.CharucoDetector(b) for b in boards]
    obj_points, img_points, names, size = [], [], [], None
    for path in sorted(FRAMES.glob("frame_*.jpg")):
        img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        size = img.shape[::-1]
        found = [(det.detectBoard(img), b) for det, b in zip(detectors, boards)]
        (corners, ids, _, _), board = max(
            found, key=lambda f: 0 if f[0][1] is None else len(f[0][1])
        )
        if ids is None or len(ids) < 6:
            print(f"{path.name}: skipped ({0 if ids is None else len(ids)} corners)")
            continue
        obj, imgp = board.matchImagePoints(corners, ids)
        obj_points.append(obj)
        img_points.append(imgp)
        names.append(path.name)
    if len(obj_points) < 8:
        raise SystemExit(f"only {len(obj_points)} usable frames, need 8 or more")

    # k3 fixed at 0: with ~30 views it fits as well and is more stable. Views
    # near the image edges matter: without them fx was biased by ~2 %.
    rms, K, dist, rvecs, tvecs, _, _, per_view = cv2.calibrateCameraExtended(
        obj_points, img_points, size, None, None, flags=cv2.CALIB_FIX_K3
    )[:8]
    print(f"\n{len(obj_points)} frames, image size {size}, RMS reprojection error {rms:.3f} px")
    for name, err in zip(names, per_view.ravel()):
        flag = "  <- high" if err > 2 * rms else ""
        print(f"  {name}: {err:.3f} px{flag}")

    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    hfov = np.degrees(2 * np.arctan(size[0] / 2 / fx))
    vfov = np.degrees(2 * np.arctan(size[1] / 2 / fy))
    print(f"\nfx {fx:.1f}  fy {fy:.1f}  cx {cx:.1f}  cy {cy:.1f}  -> FOV {hfov:.1f} x {vfov:.1f} deg")
    print("distortion", np.round(dist.ravel(), 4).tolist())

    old = Path("config/camera_matrice.txt")
    if old.exists():
        K0 = np.loadtxt(old)
        fx_old = K0[0, 0] * size[0] / 3280
        print(f"old 2022 calibration scaled to {size[0]} px: fx {fx_old:.1f} "
              f"({(fx_old / fx - 1) * 100:+.1f} % vs new)")

    OUT.write_text(json.dumps({
        "image_size": list(size),
        "camera_matrix": K.tolist(),
        "distortion": dist.ravel().tolist(),
        "rms_px": rms,
        "frames": len(obj_points),
        "date": time.strftime("%Y-%m-%d"),
        "board": {"layouts": LAYOUTS, "square_m": SQUARE_M, "marker_m": MARKER_M,
                  "dictionary": "DICT_5X5_100"},
    }, indent=2) + "\n")
    print(f"\nwrote {OUT}")


if __name__ == "__main__":
    main()
