import math
import random
import time

import pytest
from fastapi.testclient import TestClient

from pyrobot.config import Config
from pyrobot.control import Turn, wrap180
from pyrobot.hardware import create_hardware
from pyrobot.hardware.sim import SimMotors
from pyrobot.robot import Robot
from pyrobot.server import create_app


@pytest.mark.parametrize(
    "angle, expected",
    [(0, 0), (180, 180), (-180, 180), (190, -170), (-190, 170), (360, 0), (725, 5)],
)
def test_wrap180(angle, expected):
    assert wrap180(angle) == pytest.approx(expected)


class SpinModel:
    """Robot spinning in place, as measured: dead zone 0.20, 200 deg/s per
    unit of power above it, ~0.05 s lag, plus random stick-slip."""

    def __init__(self, heading=0.0, stick_slip=0.0, seed=0):
        self.heading = heading
        self.rate = 0.0
        self.stick_slip = stick_slip
        self.rng = random.Random(seed)

    def step(self, left: float, right: float, dt: float) -> None:
        spin = (right - left) / 2
        excess = abs(spin) - 0.20
        target = math.copysign(excess * 200.0, spin) if excess > 0 else 0.0
        if target and self.stick_slip:
            target *= 1 + self.stick_slip * self.rng.uniform(-1, 1)
        self.rate += (target - self.rate) * min(1.0, dt / 0.05)
        self.heading += self.rate * dt


def run_turn(start: float, angle: float, stick_slip=0.0, seed=0):
    model = SpinModel(start, stick_slip, seed)
    goal = Turn(target=start + angle)
    dt, t, trace = 0.02, 0.0, []
    while t < 10:
        out = goal.update(model.heading, model.rate, t)
        if out is None:
            return goal.result, trace
        for _ in range(4):  # plant simulated finer than the 50 Hz loop
            model.step(*out, dt / 4)
        trace.append(model.heading)
        t += dt
    raise AssertionError("goal never finished")


@pytest.mark.parametrize("angle", [5, -10, 30, -45, 90, -90, 180, -179, 270])
@pytest.mark.parametrize("stick_slip", [0.0, 0.4])
def test_turn_reaches_target(angle, stick_slip):
    result, trace = run_turn(start=20.0, angle=angle, stick_slip=stick_slip, seed=angle)
    assert result["status"] == "done"
    assert abs(result["error"]) <= 1.5
    # Overshoot past the target, in the direction of the turn.
    target = 20.0 + angle
    sign = 1 if wrap180(angle) > 0 else -1
    overshoot = max(sign * wrap180(h - target) for h in trace[len(trace) // 2 :])
    assert overshoot < 3.0
    assert result["duration"] < 5.0


def test_turn_crosses_the_180_boundary():
    # 170 -> -170 is a 20 deg left turn, not 340 to the right.
    result, trace = run_turn(start=170.0, angle=20.0)
    assert result["status"] == "done"
    assert max(trace) < 195


def test_turn_gives_up_when_stuck():
    goal = Turn(target=3.0)  # small error: starts near the minimum power
    t, powers = 0.0, []
    while (out := goal.update(0.0, 0.0, t)) is not None:  # never moves
        powers.append(out[1])
        t += 0.02
    assert goal.result["status"] == "stuck"
    assert 1.4 < goal.result["duration"] < 2.0
    assert powers[-1] > powers[0]  # pushed harder before giving up


def test_turn_times_out_when_too_slow():
    goal = Turn(target=90.0)
    t, heading = 0.0, 0.0
    while goal.update(heading, 5.0, t) is not None:  # crawls at 5 deg/s
        heading += 5.0 * 0.02
        t += 0.02
    assert goal.result["status"] == "timeout"


class FakeImu:
    class state:
        calibrated = True
        heading = 0.0
        rate = 0.0
        handled = False

    def set_motors_stopped(self, stopped):
        pass


def test_manual_drive_cancels_goal():
    done = []
    robot = Robot(SimMotors(), Config(), imu=FakeImu())
    robot.on_goal_done = done.append
    robot.start_goal(Turn(target=90))
    robot.control_step()
    assert robot.left < 0 < robot.right  # turning left
    robot.drive(0.5, 0)
    assert robot.goal is None and done[0]["status"] == "manual"


def test_turn_over_websocket_with_sim():
    cfg = Config()
    hw = create_hardware(cfg, sim=True)
    hw.camera = hw.tof = None
    app = create_app(cfg, hw)
    with TestClient(app) as client, client.websocket_connect("/ws") as ws:
        assert ws.receive_json()["type"] == "hello"
        time.sleep(0.1)
        ws.send_json({"type": "turn", "angle": -60})  # right
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            msg = ws.receive_json()
            if msg["type"] == "goal_done":
                break
        assert msg["type"] == "goal_done" and msg["status"] == "done", msg
        assert abs(msg["error"]) <= 1.5
        assert msg["heading"] == pytest.approx(-60, abs=1.5)


def test_lifted_robot_stops_and_refuses_to_drive():
    imu = FakeImu()
    imu.state = type("S", (), dict(vars(FakeImu.state)))  # own copy
    done = []
    motors = SimMotors()
    robot = Robot(motors, Config(), imu=imu)
    robot.on_goal_done = done.append
    robot.start_goal(Turn(target=90))
    robot.control_step()
    assert motors.right > 0

    imu.state.handled = True
    robot.control_step()
    assert (motors.left, motors.right) == (0, 0)
    assert done[-1]["status"] == "lifted"

    robot.drive(1, 0)
    assert (motors.left, motors.right) == (0, 0)
    with pytest.raises(RuntimeError):
        robot.start_goal(Turn(target=0))
