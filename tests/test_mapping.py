import json
import math

import numpy as np
import pytest

from pyrobot.config import Config
from pyrobot.control import Scan
from pyrobot.mapping import Mapper, Pose, analyse_reading, median_frame, reading_rays, zone_angles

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


def fake_reading(pose: Pose, cfg: Config, overhang=None, bar=None) -> tuple[list[int], list[bool]]:
    """ToF frame at `pose` from 3D geometry: floor, walls (ROOM, BOX),
    optionally a bed-like overhang (x0, y0, x1, y1, height) and a low
    horizontal bar (x, height) across the room."""
    from pyrobot.mapping import zone_angles

    a0 = math.radians(pose.heading)
    sx = pose.x + cfg.tof_offset_m * math.cos(a0)
    sy = pose.y + cfg.tof_offset_m * math.sin(a0)
    h = cfg.tof_height_m
    distance, valid = [0] * 64, [False] * 64
    for row in range(8):
        for col in range(8):
            bearing, elev = zone_angles(cfg, row, col)
            a, e = math.radians(pose.heading + bearing), math.radians(elev)
            walls = min(ray_to_box(sx, sy, a, ROOM, True), ray_to_box(sx, sy, a, BOX, False))
            d = walls / math.cos(e)
            if e < 0:
                d = min(d, h / math.sin(-e))  # the floor
            if overhang and e > 0:
                x0, y0, x1, y1, height = overhang
                t = (height - h) / math.sin(e)  # along the beam
                px, py = sx + t * math.cos(e) * math.cos(a), sy + t * math.cos(e) * math.sin(a)
                if t < d and x0 <= px <= x1 and y0 <= py <= y1:
                    d = t
            if bar and abs(math.cos(a)) > 1e-6:
                bx, height = bar
                t = (bx - sx) / (math.cos(a) * math.cos(e))
                if 0 < t < d and abs(h + t * math.sin(e) - height) < 0.015:
                    d = t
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


def zone_distance_for_height(cfg, row, z):
    """Distance at which a zone's beam is at height z."""
    from pyrobot.mapping import zone_angles

    e = math.radians(zone_angles(cfg, row, 0)[1])
    return (z - cfg.tof_height_m) / math.sin(e)


def test_reading_classifies_by_height():
    cfg = Config()
    distance, valid = [0] * 64, [False] * 64

    def put(row, col, d):
        distance[row * 8 + col], valid[row * 8 + col] = int(d * 1000), True

    # Column 0: an obstacle 8 cm high, seen by row 4 (slightly downward).
    put(4, 0, 0.6)
    # Column 3: only the floor (row 7): free up to it, no obstacle.
    put(7, 3, zone_distance_for_height(cfg, 7, 0.0))
    # Column 5: something at 30 cm height (row 0): overhead, not an obstacle.
    put(0, 5, zone_distance_for_height(cfg, 0, 0.30))
    put(3, 5, 3.5)  # ... with open space under it at robot height
    # Column 7: nothing within range at the horizon.
    put(4, 7, 3.5)
    reading = analyse_reading(distance, valid, cfg)
    by_bearing = {round(r.bearing, 1): r for r in reading.rays}
    b0 = round(zone_angles(cfg, 0, 0)[0], 1)
    assert by_bearing[b0].hit and by_bearing[b0].range == pytest.approx(0.6, abs=0.01)
    floor_ray = by_bearing[round(zone_angles(cfg, 0, 3)[0], 1)]
    assert not floor_ray.hit
    assert floor_ray.range == pytest.approx(cfg.tof_height_m / math.tan(math.radians(-zone_angles(cfg, 7, 0)[1])), abs=0.01)
    assert [round(b, 1) for b, _, _ in reading.overhead] == [round(zone_angles(cfg, 0, 5)[0], 1)]
    far = by_bearing[round(zone_angles(cfg, 0, 7)[0], 1)]
    assert not far.hit and far.range == pytest.approx(cfg.map_max_range_m, abs=0.01)


def test_robot_sees_under_a_bed_but_not_under_a_low_bar():
    cfg = Config()
    # A bed: underside 30 cm high from x = 0.6 m on, over the whole width.
    bed = (0.6, -1.2, 1.6, 1.0, 0.30)
    mapper = Mapper(cfg)
    mapper.add_frame(*fake_reading(Pose(), cfg, overhang=bed), 0.0, weight=1.0)
    assert occupied_near(mapper, 1.6, 0.0)  # the wall behind, seen under the bed
    assert not occupied_near(mapper, 0.8, 0.0, r=0.02)  # under the bed: not an obstacle
    # ... but covered, as an area under the bed's edge.
    g = mapper.grid
    c = g.to_cells(np.array([[0.9, 0.0]]))[0]
    assert g.overhead[c[1], c[0]] > 0
    c = g.to_cells(np.array([[0.3, 0.0]]))[0]
    assert g.overhead[c[1], c[0]] == 0  # before the bed
    # A bar 12 cm high at x = 0.5 m: lower than the robot, an obstacle.
    mapper = Mapper(cfg)
    mapper.add_frame(*fake_reading(Pose(), cfg, bar=(0.5, 0.12)), 0.0, weight=1.0)
    assert occupied_near(mapper, 0.5, 0.0)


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
    mapper.see_marker(5, forward=1.0, right=0.1, imu_heading=90.0)
    m = mapper.landmarks[5]
    assert (m.x, m.y) == (pytest.approx(0.6), pytest.approx(1.2 + cfg.camera_offset_m))
    # A second, farther sighting moves it less than halfway.
    mapper.see_marker(5, forward=2.0, right=0.1, imu_heading=90.0)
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


def test_wall_top_alone_is_not_covered():
    """Only the top row echoes (the lower ones glance off the floor): the
    hit is high, but nothing shows open space under it."""
    cfg = Config()
    distance, valid = [0] * 64, [False] * 64
    for col in range(8):
        d = zone_distance_for_height(cfg, 0, 0.30)
        distance[col], valid[col] = int(d * 1000), True
    reading = analyse_reading(distance, valid, cfg)
    assert reading.overhead == []
    # Same, with the floor seen far enough below: now it is covered.
    for col in range(8):
        distance[7 * 8 + col], valid[7 * 8 + col] = int(zone_distance_for_height(cfg, 7, 0.0) * 1000), True
        distance[3 * 8 + col], valid[3 * 8 + col] = 3500, True  # nothing ahead at robot height
    assert len(analyse_reading(distance, valid, cfg).overhead) == 8


def sighting(cfg, robot: Pose, mark_xy, mark_facing):
    """What the camera measures (forward, right, facing in the robot
    frame) for a marker at `mark_xy` facing `mark_facing` (map, deg)."""
    a = math.radians(robot.heading)
    dx, dy = mark_xy[0] - robot.x, mark_xy[1] - robot.y
    ahead = dx * math.cos(a) + dy * math.sin(a) - cfg.camera_offset_m
    left = -dx * math.sin(a) + dy * math.cos(a)
    return {"forward": ahead, "right": -left, "facing": mark_facing - robot.heading}


MARK = ((1.2, 0.3), 190.0)  # on a wall ahead, facing back towards the robot


def anchored_mapper(cfg):
    mapper = Mapper(cfg)
    for _ in range(Mapper.FREEZE_SIGHTINGS):
        mapper.see_marker(7, imu_heading=0.0, **sighting(cfg, Pose(0, 0, 0), *MARK))
    assert mapper.landmarks[7].anchored
    return mapper


def test_marker_is_placed_with_its_facing():
    mapper = anchored_mapper(cfg := Config())
    m = mapper.landmarks[7]
    assert (m.x, m.y) == (pytest.approx(1.2), pytest.approx(0.3))
    assert wrap(m.facing - 190.0) == pytest.approx(0.0, abs=1e-6)


def wrap(a):
    return (a + 180) % 360 - 180


def test_anchored_marker_corrects_drift():
    cfg = Config()
    mapper = anchored_mapper(cfg)
    # The robot drives to (0.5, -0.2) turned 20 deg, but dead reckoning
    # says (0.58, -0.15).
    truth = Pose(0.5, -0.2, 20.0)
    mapper.x, mapper.y = 0.58, -0.15
    for _ in range(30):  # still for a few seconds: ~4 sightings per second
        e = mapper.see_marker(7, imu_heading=20.0, **sighting(cfg, truth, *MARK))
    assert e["action"] == "corrected"
    assert (mapper.x, mapper.y) == (pytest.approx(0.5, abs=0.005), pytest.approx(-0.2, abs=0.005))


def test_marker_outliers_ignored_then_forgotten():
    cfg = Config()
    mapper = anchored_mapper(cfg)
    moved = ((1.2, 0.9), 190.0)  # someone moved the marker by 60 cm
    for k in range(Mapper.MOVED_AFTER - 1):
        e = mapper.see_marker(7, imu_heading=0.0, **sighting(cfg, Pose(), *moved))
        assert e["action"] == "outlier"
    assert (mapper.x, mapper.y) == (0.0, 0.0)  # not pulled
    e = mapper.see_marker(7, imu_heading=0.0, **sighting(cfg, Pose(), *moved))
    assert e["action"] == "moved, forgotten" and 7 not in mapper.landmarks


def test_saved_map_then_located_by_a_marker(tmp_path):
    cfg = Config()
    mapper = anchored_mapper(cfg)
    mapper.add_scan(scan_at(Pose(0, 0, 0), cfg))
    path = tmp_path / "map.npz"
    mapper.save(path, imu_heading=0.0)

    # Reboot: the IMU heading starts at 0 wherever the robot faces now. The
    # robot was carried to (0.3, -0.4), facing 35 deg on the map.
    later = Mapper(cfg)
    assert later.load(path, imu_heading=0.0)
    assert not later.localized
    assert later.grid.occupied_cells == mapper.grid.occupied_cells
    later.add_frame(*fake_reading(Pose(), cfg), 0.0, weight=1.0)  # ignored while lost
    assert np.array_equal(later.grid.logodds, mapper.grid.logodds)

    truth = Pose(0.3, -0.4, 35.0)
    e = later.see_marker(7, imu_heading=0.0, **sighting(cfg, truth, *MARK))
    assert e["action"] == "located" and later.localized
    p = later.pose(0.0)
    assert (p.x, p.y) == (pytest.approx(0.3), pytest.approx(-0.4))
    assert wrap(p.heading - 35.0) == pytest.approx(0.0, abs=1e-6)


def test_saved_map_then_located_by_a_scan(tmp_path):
    cfg = Config()
    mapper = Mapper(cfg)
    mapper.add_scan(scan_at(Pose(0, 0, 0), cfg))
    path = tmp_path / "map.npz"
    mapper.save(path, imu_heading=0.0)
    later = Mapper(cfg)
    later.load(path, imu_heading=0.0)
    # Restarted in about the same place (moved 15 cm, turned 5 deg).
    truth = Pose(0.15, 0.0, 5.0)
    stats = later.add_scan(scan_at(truth, cfg, imu_offset=5.0))
    assert later.localized, stats
    p = later.pose(0.0)
    assert (p.x, p.y) == (pytest.approx(0.15, abs=0.04), pytest.approx(0.0, abs=0.04))
    assert wrap(p.heading - 5.0) == pytest.approx(0.0, abs=1.5)
