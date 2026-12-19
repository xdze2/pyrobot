import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from pyrobot.config import Config  # noqa: E402
from pyrobot.vision.markers import MarkerDetector  # noqa: E402


def render(detector: MarkerDetector, marker_id: int, distance: float, yaw_deg: float, size: float):
    """Image of a marker `distance` m ahead, turned by `yaw_deg` about the
    vertical axis (no lens distortion)."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    px = 600
    marker = cv2.aruco.generateImageMarker(dictionary, marker_id, px)
    sheet = np.full((px * 2, px * 2), 255, np.uint8)  # white margin around
    sheet[px // 2 : px // 2 + px, px // 2 : px // 2 + px] = marker
    h = size  # the sheet is twice the marker size
    sheet_3d = np.array([[-h, -h, 0], [h, -h, 0], [h, h, 0], [-h, h, 0]], np.float64)
    yaw = np.radians(yaw_deg)
    R = np.array([[np.cos(yaw), 0, np.sin(yaw)], [0, 1, 0], [-np.sin(yaw), 0, np.cos(yaw)]])
    pts_cam = sheet_3d @ R.T + np.array([0, 0, distance])
    proj = (detector.K @ pts_cam.T).T
    dst = (proj[:, :2] / proj[:, 2:]).astype(np.float32)
    src = np.float32([[0, 0], [2 * px, 0], [2 * px, 2 * px], [0, 2 * px]])
    H = cv2.getPerspectiveTransform(src, dst)
    return cv2.warpPerspective(sheet, H, (800, 600), borderValue=128)


@pytest.mark.parametrize("distance, yaw", [(0.3, 0), (0.4, 20), (0.6, -25), (0.25, 10)])
def test_marker_distance_and_yaw(distance, yaw):
    cfg = Config()
    detector = MarkerDetector(cfg)
    detector.dist = np.zeros(5)  # the rendering has no lens distortion
    poses = detector.detect(render(detector, 19, distance, yaw, dict(cfg.marker_sizes_m)[19]))
    assert set(poses) == {19}
    p = poses[19]
    assert p.distance == pytest.approx(distance, rel=0.02)
    # A turned marker's plane passes closer to the camera.
    assert p.plane_distance == pytest.approx(distance * np.cos(np.radians(yaw)), rel=0.03)
    assert abs(p.yaw) == pytest.approx(abs(yaw), abs=1.5)
    assert abs(p.bearing) < 1.0  # straight ahead


def test_yaw_sign_follows_the_turn():
    cfg = Config()
    detector = MarkerDetector(cfg)
    detector.dist = np.zeros(5)
    yaws = [detector.detect(render(detector, 8, 0.4, y, cfg.marker_size_m))[8].yaw for y in (-20, 0, 20)]
    assert yaws[0] < yaws[1] < yaws[2] or yaws[0] > yaws[1] > yaws[2]
    assert abs((yaws[2] - yaws[0]) - np.sign(yaws[2] - yaws[0]) * 40) < 2


def test_markers_of_another_size():
    """The same image, but a marker known to be smaller: so it is nearer."""
    cfg = Config(marker_size_m=0.10, marker_sizes_m=((19, 0.05),))
    detector = MarkerDetector(cfg)
    detector.dist = np.zeros(5)
    for marker_id, distance in ((24, 0.4), (19, 0.2)):
        pose = detector.detect(render(detector, marker_id, 0.4, 0, 0.10))[marker_id]
        assert pose.distance == pytest.approx(distance, rel=0.02)
