"""ArUco marker poses from camera frames, using the camera calibration.

Used as an independent reference to check the robot's motion: the marker's
yaw seen by the camera changes by exactly the robot's rotation (wherever
the camera sits on the robot), and the camera's distance to the marker
plane gives the distance driven.
"""

import json
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

from pyrobot.config import Config

ROOT = Path(__file__).resolve().parents[2]


@dataclass
class MarkerPose:
    distance: float  # m, camera to marker centre
    plane_distance: float  # m, camera to the marker plane (along its normal)
    bearing: float  # deg, direction of the marker centre, + = right
    yaw: float  # deg, marker orientation seen by the camera
    side_px: float  # marker size in the image (detection quality)
    right: float = 0.0  # m, marker centre in the camera frame: to the right
    forward: float = 0.0  # m, ... and ahead
    # Which way the marker's front points, in the robot's frame (deg, CCW
    # from straight ahead): 180 = facing the robot squarely.
    facing: float = 180.0
    corners: list = field(default_factory=list)  # 4 image points [x, y], px


class MarkerDetector:
    def __init__(self, cfg: Config | None = None):
        cfg = cfg or Config()
        cal = json.loads((ROOT / cfg.camera_calibration).read_text())
        self.K = np.array(cal["camera_matrix"])
        self.dist = np.array(cal["distortion"])
        self._size, self._sizes = cfg.marker_size_m, dict(cfg.marker_sizes_m)
        self._detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        )

    def _corners_3d(self, marker_id: int) -> np.ndarray:
        h = self._sizes.get(marker_id, self._size) / 2
        return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)

    def detect(self, image) -> dict[int, MarkerPose]:
        """`image`: grayscale array, or JPEG bytes from the camera stream."""
        if isinstance(image, (bytes, bytearray)):
            image = cv2.imdecode(np.frombuffer(image, np.uint8), cv2.IMREAD_GRAYSCALE)
        corners, ids, _ = self._detector.detectMarkers(image)
        poses = {}
        if ids is None:
            return poses
        for c, marker_id in zip(corners, ids.ravel()):
            pts = c.reshape(4, 2)
            ok, rvec, tvec = cv2.solvePnP(
                self._corners_3d(int(marker_id)), pts, self.K, self.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
            if not ok:
                continue
            R, _ = cv2.Rodrigues(rvec)
            normal = R[:, 2]  # marker normal in the camera frame
            camera_in_marker = (-R.T @ tvec).ravel()
            centre = cv2.undistortPoints(pts.mean(axis=0).reshape(1, 1, 2), self.K, self.dist)
            poses[int(marker_id)] = MarkerPose(
                distance=float(np.linalg.norm(tvec)),
                plane_distance=float(abs(camera_in_marker[2])),
                bearing=float(np.degrees(np.arctan(centre.ravel()[0]))),
                yaw=float(np.degrees(np.arctan2(normal[0], -normal[2]))),
                side_px=float(np.mean([np.linalg.norm(pts[k] - pts[(k + 1) % 4]) for k in range(4)])),
                right=float(tvec.ravel()[0]),
                forward=float(tvec.ravel()[2]),
                # Camera frame: x right, z ahead; robot frame: ahead, left.
                facing=float(np.degrees(np.arctan2(-normal[0], normal[2]))),
                corners=[[round(float(x), 1), round(float(y), 1)] for x, y in pts],
            )
        return poses
