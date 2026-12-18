import json
import time
from pathlib import Path

from fastapi.testclient import TestClient

from pyrobot.config import Config
from pyrobot.hardware import create_hardware
from pyrobot.hardware.imu import HandlingDetector, StillnessTracker
from pyrobot.hardware.sim import SimImu, SimMotors
from pyrobot.server import create_app


def test_bias_updated_after_a_still_window():
    tracker = StillnessTracker(window_s=1.0, max_rate_dps=1.5)
    new = None
    for i in range(101):  # 1 s at 100 Hz, true bias 0.8 deg/s
        new = tracker.add(i * 0.01, 0.8, bias=0.5, still=True) or new
    assert new is not None and abs(new - 0.8) < 1e-9


def test_bias_not_updated_while_moving():
    tracker = StillnessTracker(window_s=1.0, max_rate_dps=1.5)
    results = []
    for i in range(300):
        t = i * 0.01
        results.append(tracker.add(t, 0.5, bias=0.5, still=False))  # motors on
        results.append(tracker.add(t, 40.0, bias=0.5, still=True))  # pushed by hand
    assert results == [None] * len(results)


def test_sim_heading_turning_right_is_negative():
    motors = SimMotors()
    imu = SimImu(Config(), motors)
    imu.start()
    try:
        motors.set(0.5, -0.5)  # spin right (clockwise)
        time.sleep(0.3)
        assert imu.state.heading < -5
        motors.set(0.05, -0.05)  # inside the dead zone: stops turning
        time.sleep(0.3)
        h = imu.state.heading
        time.sleep(0.2)
        assert abs(imu.state.heading - h) < 1
    finally:
        imu.stop()


def test_record_run_over_websocket(tmp_path: Path):
    cfg = Config(record_dir=str(tmp_path), max_power=1.0)
    hw = create_hardware(cfg, sim=True)
    hw.camera = None
    app = create_app(cfg, hw)
    with TestClient(app) as client, client.websocket_connect("/ws") as ws:
        assert ws.receive_json()["type"] == "hello"
        ws.send_json({"type": "record_start", "name": "spin test/1"})
        for _ in range(5):
            ws.send_json({"type": "drive", "speed": 0, "turn": 0.6})
            time.sleep(0.1)
        ws.send_json({"type": "record_stop"})
        while (msg := ws.receive_json())["type"] != "record_saved":
            pass
    path = Path(msg["path"])
    assert path.parent == tmp_path and "spin_test_1" in path.name
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert len(rows) == msg["rows"] > 10
    assert rows[-1]["heading"] < rows[0]["heading"]  # turned right
    assert any("tof" in row for row in rows)


UP = (0.04, 0.10, -0.994)  # as measured: chip upside down, tilted ~6 deg
FLAT_ACC = UP  # at rest the accelerometer reads +1 g along "up"


def feed(detector, seconds, acc, gyro, t0=0.0, hz=200):
    t = t0
    for _ in range(int(seconds * hz)):
        detector.update(t, acc, gyro, UP)
        t += 1 / hz
    return t


def test_spinning_on_the_floor_is_not_handling():
    d = HandlingDetector()
    yaw_only = tuple(120 * u for u in UP)  # fast spin around "up"
    feed(d, 2, FLAT_ACC, yaw_only)
    assert not d.handled


def test_short_braking_jolt_is_not_handling():
    d = HandlingDetector()
    t = feed(d, 1, FLAT_ACC, (0, 0, 0))
    jolt = (FLAT_ACC[0] + 0.4, FLAT_ACC[1], FLAT_ACC[2])  # 0.4 g for 50 ms
    t = feed(d, 0.05, jolt, (0, 0, 0), t)
    feed(d, 0.5, FLAT_ACC, (0, 0, 0), t)
    assert not d.handled


def test_lifting_is_detected_then_clears_when_put_down():
    d = HandlingDetector()
    t = feed(d, 1, FLAT_ACC, (0, 0, 0))
    t = feed(d, 0.2, FLAT_ACC, (60, 0, 0), t)  # pitched while picked up
    assert d.handled
    t = feed(d, 0.5, FLAT_ACC, (0, 0, 0), t)
    assert d.handled  # not yet: must stay calm for a second
    feed(d, 0.6, FLAT_ACC, (0, 0, 0), t)
    assert not d.handled


def test_held_at_an_angle_is_detected():
    d = HandlingDetector()
    t = feed(d, 1, FLAT_ACC, (0, 0, 0))
    tilted = (0.0, 0.5, -0.87)  # ~30 deg from "up", held still
    feed(d, 1, tilted, (0, 0, 0), t)
    assert d.handled
