import json
import math

import numpy as np
import pytest

from pyrobot.config import Config
from pyrobot.control import Scan
from pyrobot.mapping import Mapper, Pose, median_frame, reading_rays

# A room: walls of a box, plus a box-shaped obstacle (x0, y0, x1, y1).
ROOM = (-1.0, -1.2, 1.6, 1.0)
BOX = (0.6, 0.3, 0.9, 0.5)


def ray_to_box(ox, oy, a, box, inside):
    """Distance from (ox, oy) along angle a to the box's edges."""
    dx, dy = math.cos(a), math.sin(a)
    x0, y0, x1, y1 = box
    best = math.inf
    for x in (x0, x1):
        if abs(dx) > 1e-9:
            t = (x - ox) / dx
            if t > 1e-6 and y0 <= oy + t * dy <= y1:
                best = min(best, t)
    for y in (y0, y1):
        if abs(dy) > 1e-9:
            t = (y - oy) / dy
            if t > 1e-6 and x0 <= ox + t * dx <= x1:
                best = min(best, t)
    return best


def fake_reading(pose: Pose, cfg: Config) -> tuple[list[int], list[bool]]:
    """ToF frame at `pose`: the map rows see the walls, the others nothing."""
    a0 = math.radians(pose.heading)
    sx = pose.x + cfg.tof_offset_m * math.cos(a0)
    sy = pose.y + cfg.tof_offset_m * math.sin(a0)
    distance, valid = [0] * 64, [False] * 64
    for col in range(8):
        a = math.radians(pose.heading + (3.5 - col) * cfg.tof_hfov_deg / 8 + cfg.tof_yaw_deg)
        d = min(ray_to_box(sx, sy, a, ROOM, True), ray_to_box(sx, sy, a, BOX, False))
        for row in cfg.map_rows:
            if d < 4.0:
                distance[row * 8 + col] = int(d * 1000)
                valid[row * 8 + col] = True
    return distance, valid


def scan_at(pose: Pose, cfg: Config, imu_offset=0.0):
    """Readings for a scan; headings as the IMU reports them."""
    readings = []
    for off in cfg.scan_offsets_deg:
        p = Pose(pose.x, pose.y, pose.heading + off)
        readings.append((p.heading - imu_offset, *fake_reading(p, cfg)))
    return readings


def occupied_near(mapper: Mapper, x: float, y: float, r=0.05) -> bool:
    g = mapper.grid
    c = g.to_cells(np.array([[x, y]]))[0]
    k = int(math.ceil(r / g.cell))
    patch = g.logodds[c[1] - k : c[1] + k + 1, c[0] - k : c[0] + k + 1]
    return bool((patch > 0.5).any())


def test_reading_rays_skip_floor_and_far():
    cfg = Config()
    distance, valid = [0] * 64, [False] * 64
    distance[3 * 8 + 0], valid[3 * 8 + 0] = 800, True  # column 0: 0.8 m
    distance[5 * 8 + 0], valid[5 * 8 + 0] = 600, True  # nearer, same column
    distance[3 * 8 + 7], valid[3 * 8 + 7] = 3500, True  # too far: free only
    distance[6 * 8 + 4], valid[6 * 8 + 4] = 480, True  # floor row: not used
    rays = reading_rays(distance, valid, cfg)
    assert len(rays) == 2
    assert rays[0].range == pytest.approx(0.6) and rays[0].hit
    assert rays[0].bearing == pytest.approx(3.5 * cfg.tof_hfov_deg / 8 + cfg.tof_yaw_deg)  # left
    assert rays[1].range == cfg.map_max_range_m and not rays[1].hit


def test_far_reading_marks_free_space_only():
    from pyrobot.mapping import OccupancyGrid, Ray

    cfg = Config()
    grid = OccupancyGrid(cfg)
    grid.integrate(Pose(), [Ray(0.0, cfg.map_max_range_m, hit=False)])
    assert grid.occupied_cells == 0
    c = grid.to_cells(np.array([[1.5, 0.0]]))[0]
    assert grid.logodds[c[1], c[0]] < 0


def test_median_frame_drops_flicker():
    frames = [{"distance": [1000 + k] * 64, "valid": [True] * 63 + [k == 0]} for k in range(3)]
    distance, valid = median_frame(frames)
    assert distance[0] == 1001 and valid[0]
    assert not valid[63]


def test_scan_maps_the_walls():
    cfg = Config()
    mapper = Mapper(cfg)
    mapper.add_scan(scan_at(Pose(0, 0, 0), cfg))
    # Wall ahead at x = 1.6 (straight ahead), the box, the side walls.
    assert occupied_near(mapper, 1.6, 0.0)
    assert occupied_near(mapper, 0.6, 0.4)
    assert occupied_near(mapper, 0.0, 1.0)  # left, at +90
    assert occupied_near(mapper, 0.0, -1.2)  # right, at -90
    # Between the robot and the wall ahead: free.
    g = mapper.grid
    c = g.to_cells(np.array([[0.8, -0.2]]))[0]
    assert g.logodds[c[1], c[0]] < 0
    # Behind the robot (not scanned on the cable): unknown.
    c = g.to_cells(np.array([[-0.6, 0.0]]))[0]
    assert g.logodds[c[1], c[0]] == 0


@pytest.mark.parametrize("error", [(-0.06, 0.0), (0.05, 0.04), (0.0, -0.07)])
def test_scan_matching_corrects_dead_reckoning(error):
    cfg = Config()
    mapper = Mapper(cfg)
    mapper.add_scan(scan_at(Pose(0, 0, 0), cfg))
    # The robot really drives 0.4 m forward; dead reckoning is off by `error`.
    true_pose = Pose(0.4, 0.0, 0.0)
    mapper.moved(0.4 + error[0], 0.0)
    mapper.y += error[1]
    stats = mapper.add_scan(scan_at(true_pose, cfg))
    assert stats["matched"]
    assert stats["score_after"] > stats["score_before"]
    assert mapper.x == pytest.approx(true_pose.x, abs=0.03)
    assert mapper.y == pytest.approx(true_pose.y, abs=0.03)


def test_scan_matching_corrects_heading_drift():
    cfg = Config()
    mapper = Mapper(cfg)
    mapper.add_scan(scan_at(Pose(0, 0, 0), cfg))
    mapper.moved(0.3, 0.0)
    # The gyro drifted: it reads 2.5 deg more than the truth.
    stats = mapper.add_scan(scan_at(Pose(0.3, 0, 0), cfg, imu_offset=-2.5))
    assert stats["matched"]
    assert mapper.pose(2.5).heading == pytest.approx(0.0, abs=1.1)


def test_heading_zeroed_keeps_the_map_frame():
    mapper = Mapper(Config())
    mapper.heading_zeroed(30.0)  # IMU was at 30, now reads 0
    assert mapper.pose(0.0).heading == 30.0
    mapper.moved(1.0, 0.0)  # driving at IMU heading 0 = map heading 30
    assert (mapper.x, mapper.y) == pytest.approx((math.cos(math.radians(30)), 0.5))


def test_scan_goal_visits_each_stop_and_returns():
    from test_control import SpinModel

    cfg = Config()
    model = SpinModel(10.0)
    stops = [10.0 + a for a in cfg.scan_offsets_deg]
    goal = Scan(stops, final=10.0)
    t, dt, frame_t = 0.0, 0.02, 0.0
    while t < 60:
        if t - frame_t >= 1 / 15:  # ToF frames at 15 Hz
            frame_t = t
            goal.on_tof({"distance": [int(1000 + model.heading)] * 64, "valid": [True] * 64})
        out = goal.update(model.heading, model.rate, t)
        if out is None:
            break
        for _ in range(4):
            model.step(*out, dt / 4)
        t += dt
    assert goal.result["status"] == "done"
    assert len(goal.readings) == len(stops)
    for (heading, distance, _), stop in zip(goal.readings, stops):
        assert heading == pytest.approx(stop, abs=1.5)
        # Frames were collected after the turn, at that heading.
        assert distance[0] == pytest.approx(1000 + stop, abs=2)
    assert model.heading == pytest.approx(10.0, abs=1.5)


def test_scan_without_tof_gives_up():
    from test_control import SpinModel

    model = SpinModel(0.0)
    goal = Scan([0.0, 30.0])
    t = 0.0
    while t < 20:
        out = goal.update(model.heading, model.rate, t)
        if out is None:
            break
        model.step(*out, 0.02)
        t += 0.02
    assert goal.result["status"] == "no tof"


def test_weak_match_keeps_dead_reckoning():
    cfg = Config()
    mapper = Mapper(cfg)
    mapper.add_scan(scan_at(Pose(0, 0, 0), cfg))
    mapper.moved(0.3, 0.0)
    # The second scan sees a different room (everything moved): no fit.
    global ROOM, BOX
    saved = ROOM, BOX
    ROOM, BOX = (-2.0, -0.5, 0.9, 1.8), (10, 10, 11, 11)
    try:
        stats = mapper.add_scan(scan_at(Pose(0.3, 0, 0), cfg))
    finally:
        ROOM, BOX = saved
    assert not stats["matched"] and "weak" in stats["reason"]
    assert (mapper.x, mapper.y) == (pytest.approx(0.3), pytest.approx(0.0))


def test_marker_placed_on_the_map():
    cfg = Config()
    mapper = Mapper(cfg)
    mapper.x, mapper.y = 0.5, 0.2
    # Facing +y (heading 90): a marker 1 m ahead, 0.1 m to the right
    # (camera frame) is at x = 0.5 + 0.1, y = 0.2 + 1 + camera offset.
    m = mapper.see_marker(5, forward=1.0, right=0.1, imu_heading=90.0)
    assert (m.x, m.y) == (pytest.approx(0.6), pytest.approx(1.2 + cfg.camera_offset_m))
    # A second, farther sighting moves it less than halfway.
    m = mapper.see_marker(5, forward=2.0, right=0.1, imu_heading=90.0)
    assert 1.22 < m.y < 1.72
    assert m.sightings == 2
    assert mapper.message(90.0)["landmarks"][0]["id"] == 5
    mapper.reset()
    assert mapper.landmarks == {}


def test_robot_records_when_it_stopped():
    from pyrobot.hardware.sim import SimMotors
    from pyrobot.robot import Robot

    now = [10.0]
    robot = Robot(SimMotors(), cfg := Config(), clock=lambda: now[0])
    robot.drive(0.5, 0)
    assert robot.stopped_since is None
    now[0] = 11.0
    robot.stop()
    assert robot.stopped_since == 11.0


def test_odometry_follows_the_wheel_powers():
    cfg = Config()
    mapper = Mapper(cfg)
    for _ in range(50):  # 1 s at the cruising power, heading 90 (+y)
        mapper.odometry(0.45, 0.45, 90.0, 0.02)
    assert mapper.x == pytest.approx(0.0, abs=1e-9)
    assert mapper.y == pytest.approx(0.24 * (0.45 - 0.20))  # same model as Straight
    y = mapper.y
    for _ in range(50):  # spin in place: no translation
        mapper.odometry(-0.5, 0.5, 90.0, 0.02)
    for _ in range(50):  # inside the dead zone: the robot does not move
        mapper.odometry(0.15, 0.15, 90.0, 0.02)
    assert mapper.y == pytest.approx(y)
    for _ in range(50):  # backward
        mapper.odometry(-0.45, -0.45, 90.0, 0.02)
    assert mapper.y == pytest.approx(0.0, abs=1e-9)


def test_frames_add_weaker_evidence():
    cfg = Config()
    strong, weak = Mapper(cfg), Mapper(cfg)
    distance, valid = fake_reading(Pose(), cfg)
    strong.grid.integrate(Pose(), reading_rays(distance, valid, cfg))
    weak.add_frame(distance, valid, 0.0, weight=0.2)
    assert weak.dirty
    assert weak.grid.logodds.max() == pytest.approx(0.2 * strong.grid.logodds.max())


def test_manual_driving_moves_the_robot_on_the_map():
    import time

    from fastapi.testclient import TestClient

    from pyrobot.hardware import create_hardware
    from pyrobot.server import create_app

    cfg = Config()
    app = create_app(cfg, create_hardware(cfg, sim=True))
    with TestClient(app) as client, client.websocket_connect("/ws") as ws:
        for _ in range(15):  # 1.5 s forward, repeated like the page does
            ws.send_json({"type": "drive", "speed": 0.6, "turn": 0})
            time.sleep(0.1)
        ws.send_json({"type": "stop"})
        time.sleep(0.3)
        pose, moving = None, False
        for _ in range(500):
            raw = ws.receive()
            if raw.get("text") is None:
                continue  # camera frame
            msg = json.loads(raw["text"])
            if msg.get("type") == "state":
                moving = moving or msg["left"] != 0
                if moving and msg["left"] == 0 and msg["right"] == 0:
                    pose = msg["pose"]  # first state after the stop
                    break
    # 0.6 x 0.8 max power = 0.48 -> ~0.067 m/s for ~1.5 s
    assert pose is not None and 0.07 < pose["x"] < 0.13
