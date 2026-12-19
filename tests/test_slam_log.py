import json
import math
from types import SimpleNamespace

import pytest

from pyrobot.config import Config
from pyrobot.recorder import Recorder
from pyrobot.slam import solve_nonlinear
from pyrobot.slam_log import log_from_rows, read_log

CFG = Config()
MARKER = (2.0, 0.3)


def drive(steps, marker=MARKER):
    """Recorded rows of a perfect robot: steps are (left, right, rate in
    deg/s, seconds); an image every 0.24 s."""
    rows, x, y, h, t = [], 0.0, 0.0, 30.0, 100.0  # any first gyro heading
    for left, right, rate, seconds in steps:
        for _ in range(round(seconds * 50)):
            row = {"t": round(t, 4), "left": left, "right": right, "heading": h}
            a = math.radians(h - 30)
            if len(rows) % 12 == 0:
                dx, dy = marker[0] - x, marker[1] - y
                ahead = dx * math.cos(a) + dy * math.sin(a)
                side = -dx * math.sin(a) + dy * math.cos(a)
                row["markers"] = {"t": row["t"], "seen": [
                    {"id": 24, "forward": ahead - CFG.camera_offset_m, "right": -side, "side_px": 60}]}
            rows.append(row)
            speed = sum(math.copysign(max(0, abs(p) - 0.20) * 0.24, p) for p in (left, right)) / 2
            x += speed * 0.02 * math.cos(a)
            y += speed * 0.02 * math.sin(a)
            h += rate * 0.02
            t += 0.02
    return rows, (x, y, math.radians(h - 30))


STOP = (0, 0, 0, 1.0)


def test_stops_moves_and_sightings():
    rows, end = drive([STOP, (1, 1, 0, 2.0), STOP, (-0.6, 0.6, 45, 1.0), STOP])
    log = log_from_rows(rows)
    assert log.headings == pytest.approx([0, 0, math.pi / 4], abs=0.02)
    assert log.moves[0] == pytest.approx((0.384, 0), abs=0.005)  # 0.8 * 0.24 m/s * 2 s
    assert log.moves[1] == pytest.approx((0, 0), abs=1e-9)
    assert [(s.stop, s.marker) for s in log.sightings] == [(0, 24), (1, 24), (2, 24)]
    assert (log.sightings[0].ahead, log.sightings[0].left) == pytest.approx(MARKER, abs=1e-6)


def test_turning_and_driving_without_a_pause():
    rows, end = drive([STOP, (-0.6, 0.6, 45, 1.0), (1, 1, 0, 2.0), (0.8, 1, 20, 1.0), STOP])
    log = log_from_rows(rows)
    assert len(log.headings) == 2
    assert log.moves[0] == pytest.approx(end[:2], abs=0.005)
    s = solve_nonlinear(log)
    assert s.poses[-1] == pytest.approx(end, abs=0.01)
    assert s.markers[24] == pytest.approx(MARKER, abs=0.01)
    assert s.reduced_cost < 0.1  # perfect measurements


def test_images_taken_while_moving_are_not_used():
    rows, _ = drive([STOP, (1, 1, 0, 2.0), STOP])
    for row in rows:
        if row["left"] and "markers" in row:
            row["markers"]["seen"][0]["id"] = 5
    # ... even when one is recorded after the robot stopped
    late = {"t": rows[100]["t"], "seen": [dict(rows[0]["markers"]["seen"][0], id=5)]}
    rows[170]["markers"] = late
    assert {s.marker for s in log_from_rows(rows).sightings} == {24}


def test_unusable_recordings_are_refused():
    rows, _ = drive([STOP, (1, 1, 0, 1.0), STOP])
    with pytest.raises(ValueError, match="lifted"):
        log_from_rows(rows[:60] + [rows[60] | {"handled": True}] + rows[61:])
    with pytest.raises(ValueError, match="reset"):
        log_from_rows(rows[:60] + [r | {"heading": 0.0} for r in rows[60:]])
    with pytest.raises(ValueError, match="no stop"):
        log_from_rows(rows[60:90])


def test_recorder_writes_each_sighting_once(tmp_path):
    imu = SimpleNamespace(state=SimpleNamespace(
        calibrated=True, heading=0.0, rate=0.0, bias=0.0, handled=False))
    robot = SimpleNamespace(left=0.0, right=0.0, imu=imu, goal=None)
    rec = Recorder(Config(record_dir=str(tmp_path)), robot)
    rec.start("drive")
    rec.sample()
    rec.latest_markers = {"t": 1.0, "seen": [{"id": 24, "forward": 0.8, "right": 0.1, "side_px": 60}]}
    rec.sample()
    rec.sample()
    path = rec.stop()["path"]
    rows = [json.loads(line) for line in open(path)]
    assert ["markers" in r for r in rows] == [False, True, False]
    assert rows[1]["markers"]["seen"][0]["id"] == 24
    with pytest.raises(ValueError, match="no stop"):
        read_log(path)
