import time

import pytest
from fastapi.testclient import TestClient

from pyrobot.config import Config
from pyrobot.hardware import Hardware
from pyrobot.hardware.sim import SimMotors
from pyrobot.robot import Robot, mix
from pyrobot.server import create_app


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


@pytest.mark.parametrize(
    "speed, turn, expected",
    [
        (0, 0, (0, 0)),
        (1, 0, (1, 1)),
        (-1, 0, (-1, -1)),
        (0, 1, (1, -1)),  # spin right in place
        (0.5, 0.25, (0.75, 0.25)),
        (1, 1, (1, 0)),  # scaled down, keeps the curve
        (5, 0, (1, 1)),  # clamped
    ],
)
def test_mix(speed, turn, expected):
    assert mix(speed, turn) == pytest.approx(expected)


def test_max_power_caps_wheels():
    motors = SimMotors()
    robot = Robot(motors, Config(max_power=0.5), clock=FakeClock())
    robot.drive(1, 0)
    assert (motors.left, motors.right) == (0.5, 0.5)


def test_watchdog_stops_without_fresh_commands():
    clock = FakeClock()
    motors = SimMotors()
    robot = Robot(motors, Config(max_power=1.0, command_timeout_s=0.3), clock=clock)

    robot.drive(1, 0)
    clock.now = 0.2
    assert not robot.check_watchdog()
    assert motors.left == 1

    robot.drive(1, 0)  # refreshed at 0.2
    clock.now = 0.45
    assert not robot.check_watchdog()

    clock.now = 0.6
    assert robot.check_watchdog()
    assert (motors.left, motors.right) == (0, 0)
    assert robot.watchdog_stops == 1


def test_websocket_drive_and_stop_on_disconnect():
    motors = SimMotors()
    app = create_app(Config(max_power=1.0), Hardware(motors, None, None))
    with TestClient(app) as client:
        with client.websocket_connect("/ws") as ws:
            assert ws.receive_json()["type"] == "hello"
            ws.send_json({"type": "drive", "speed": 0.5, "turn": 0})
            ws.send_json({"type": "nonsense"})
            # Wait for the server to process the drive command.
            for _ in range(50):
                if motors.left:
                    break
                time.sleep(0.01)
            assert (motors.left, motors.right) == (0.5, 0.5)
        # Disconnected: the robot must stop.
        for _ in range(50):
            if not motors.left:
                break
            time.sleep(0.01)
        assert (motors.left, motors.right) == (0, 0)


def test_page_is_served():
    app = create_app(Config(), Hardware(SimMotors(), None, None))
    with TestClient(app) as client:
        assert "Bird control" in client.get("/").text
        assert client.get("/app.js").status_code == 200
