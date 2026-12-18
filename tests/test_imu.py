import json
import time
from pathlib import Path

from fastapi.testclient import TestClient

from pyrobot.config import Config
from pyrobot.hardware import create_hardware
from pyrobot.hardware.imu import StillnessTracker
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
