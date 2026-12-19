"""Collect calibration frames from the robot's camera stream, hands-free.

    uv run --with opencv-python-headless python scripts/camera/capture_charuco.py [N] [--add]

--add keeps the frames already saved and only adds views in new places.

Hold the ChArUco board (screen or print) in front of the robot and move it
slowly: different distances (25-80 cm), tilts, and positions in the image,
including the corners. A frame is saved automatically when the board is
seen with enough corners and is in a new place / pose. Frames are the
stream's own (800x600, same field of view), so the calibration matches what
the robot uses. Output: output/calib/frame_XX.jpg
"""

import asyncio
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import websockets

URL = "ws://robot.local:8000/ws"
OUT = Path("output/calib")
# The printed board is portrait (5 x 7 squares), the screen one landscape.
LAYOUTS = [(5, 7), (7, 5)]
MIN_CORNERS = 10
MIN_INTERVAL_S = 1.0


class Detector:
    """Detects either board layout; keeps the one with the most corners."""

    def __init__(self):
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
        self.detectors = [
            cv2.aruco.CharucoDetector(cv2.aruco.CharucoBoard(sq, 0.035, 0.026, d))
            for sq in LAYOUTS
        ]

    def detectBoard(self, img):
        best = (None, None, None, None)
        for det in self.detectors:
            found = det.detectBoard(img)
            if found[1] is not None and (best[1] is None or len(found[1]) > len(best[1])):
                best = found
        return best


def signature(corners: np.ndarray) -> np.ndarray:
    """Where the board is and how big it looks: centre x, y, and spread."""
    pts = corners.reshape(-1, 2)
    return np.array([*pts.mean(axis=0), pts.std(axis=0).mean() * 2])


async def main(target: int, add: bool) -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    detector = Detector()
    saved: list[np.ndarray] = []
    if add:  # start from the frames already there
        for old in sorted(OUT.glob("frame_*.jpg")):
            corners, ids, _, _ = detector.detectBoard(cv2.imread(str(old), cv2.IMREAD_GRAYSCALE))
            if ids is not None:
                saved.append(signature(corners))
        target += len(saved)
    else:
        for old in OUT.glob("frame_*.jpg"):
            old.unlink()
    last_save = 0.0
    print(f"Show the board to the robot; collecting {target} frames (Ctrl-C to stop)")
    async with websockets.connect(URL, max_size=None) as ws:
        async for msg in ws:
            if not isinstance(msg, bytes):
                continue
            img = cv2.imdecode(np.frombuffer(msg, np.uint8), cv2.IMREAD_GRAYSCALE)
            corners, ids, _, _ = detector.detectBoard(img)
            n = 0 if ids is None else len(ids)
            status = f"\rcorners {n:2d}  saved {len(saved)}/{target}   "
            print(status, end="", flush=True)
            if n < MIN_CORNERS or time.monotonic() - last_save < MIN_INTERVAL_S:
                continue
            sig = signature(corners)
            # New enough: moved > 60 px, or size changed > 25 %, vs every saved one.
            if any(
                np.linalg.norm(sig[:2] - s[:2]) < 60 and abs(sig[2] / s[2] - 1) < 0.25
                for s in saved
            ):
                continue
            saved.append(sig)
            last_save = time.monotonic()
            cv2.imwrite(str(OUT / f"frame_{len(saved):02d}.jpg"), cv2.imdecode(
                np.frombuffer(msg, np.uint8), cv2.IMREAD_COLOR))
            print(f"\n  saved frame {len(saved)}: {n} corners at ({sig[0]:.0f}, {sig[1]:.0f})")
            if len(saved) >= target:
                break
    print(f"\nDone: {len(saved)} frames in {OUT}/")


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    asyncio.run(main(int(args[0]) if args else 20, "--add" in sys.argv))
