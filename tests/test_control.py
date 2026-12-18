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
        t = math.inf  # always fresh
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
            ws.send_json({"type": "ping"})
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


class DriveModel:
    """Two wheels as measured: dead zone 0.20, 0.24 m/s per unit of power
    above it, wheels 12 cm apart (measured), right wheel `weak` slower (forward, the
    robot curves right like the real one), ~0.05 s lag."""

    TRACK_M = 0.12

    def __init__(self, heading=0.0, weak=0.3):
        self.heading, self.rate = heading, 0.0
        self.x = self.y = 0.0  # metres, x along the starting heading
        self.v = [0.0, 0.0]
        self.weak = weak

    @staticmethod
    def wheel(p: float) -> float:
        excess = abs(p) - 0.20
        return math.copysign(excess * 0.24, p) if excess > 0 else 0.0

    def step(self, left: float, right: float, dt: float) -> None:
        target = [self.wheel(left), self.wheel(right) * (1 - self.weak)]
        k = min(1.0, dt / 0.05)
        self.v = [v + (tv - v) * k for v, tv in zip(self.v, target)]
        self.rate = math.degrees((self.v[1] - self.v[0]) / self.TRACK_M)
        self.heading += self.rate * dt
        speed = (self.v[0] + self.v[1]) / 2
        a = math.radians(self.heading)
        self.x += speed * math.cos(a) * dt
        self.y += speed * math.sin(a) * dt


def run_straight(distance: float, weak=0.3, heading=20.0):
    from pyrobot.control import Straight

    model = DriveModel(heading, weak)
    goal = Straight(distance, heading)
    dt, t, worst = 0.02, 0.0, 0.0
    start_heading = math.radians(heading)
    while t < 30:
        out = goal.update(model.heading, model.rate, t)
        if out is None:
            # Position in the starting frame: along / sideways.
            along = model.x * math.cos(start_heading) + model.y * math.sin(start_heading)
            side = -model.x * math.sin(start_heading) + model.y * math.cos(start_heading)
            return goal.result, along, side, worst
        for _ in range(4):
            model.step(*out, dt / 4)
        worst = max(worst, abs(wrap180(model.heading - heading)))
        t += dt
    raise AssertionError("goal never finished")


@pytest.mark.parametrize("distance", [0.05, 0.2, 0.5, -0.1, -0.3])
@pytest.mark.parametrize("weak", [0.0, 0.3, -0.3])
def test_straight_holds_heading_and_distance(distance, weak):
    result, along, side, worst = run_straight(distance, weak)
    assert result["status"] == "done"
    assert worst < 4.0  # heading never strays far
    assert abs(result["heading_error"]) < 1.5
    assert abs(side) < 0.01 + 0.03 * abs(distance)  # no big sideways drift
    # The wheels' mean speed drops with a weak wheel; the estimate assumes
    # the calibrated speed, so expect ~weak/2 short.
    assert along == pytest.approx(distance, rel=0.05 + abs(weak) / 2, abs=0.005)


def test_straight_without_hold_would_curve():
    model = DriveModel(0.0, weak=0.3)
    for _ in range(200):  # 2 s open loop at the cruising power
        model.step(0.45, 0.45, 0.01)
    assert model.heading < -8  # the reason for the heading hold


def test_straight_cancelled_by_drive():
    from pyrobot.control import Straight
    from pyrobot.hardware.sim import SimImu

    cfg = Config()
    motors = SimMotors()
    imu = SimImu(cfg, motors)
    robot = Robot(motors, cfg, imu=imu)
    done = []
    robot.on_goal_done = done.append
    robot.start_goal(Straight(0.3, 0.0))
    robot.control_step()
    assert motors.left > 0 and motors.right > 0
    robot.drive(0, 0)
    assert done[-1]["kind"] == "straight" and done[-1]["status"] == "manual"


class ModelImu:
    """IMU interface over a DriveModel."""

    def __init__(self, model):
        from pyrobot.hardware.imu import ImuState

        self._cls, self.model = ImuState, model
        self.state = ImuState(0.0, model.heading, model.rate, 0.0, True)

    def refresh(self, t):
        self.state = self._cls(t, self.model.heading, self.model.rate, 0.0, True)

    def set_motors_stopped(self, stopped):
        pass


def drive_by_hand(turn_at=None, seconds=2.0):
    """The page's 10 Hz drive commands, the 50 Hz control loop, the robot
    with a weak right wheel."""
    model = DriveModel(0.0, weak=0.3)
    imu = ModelImu(model)
    now = [0.0]
    motors = SimMotors()
    robot = Robot(motors, Config(), clock=lambda: now[0], imu=imu)
    headings = []
    for k in range(int(seconds / 0.02)):
        t = k * 0.02
        now[0] = t
        imu.refresh(t)
        if k % 5 == 0:  # page: every 100 ms
            turning = turn_at is not None and turn_at[0] <= t < turn_at[1]
            robot.drive(0.6, 0.3 if turning else 0.0)
        robot.control_step()
        for _ in range(4):
            model.step(motors.left, motors.right, 0.005)
        headings.append(model.heading)
    return headings


def test_manual_driving_holds_the_heading():
    headings = drive_by_hand()
    # Open loop this model curves > 8 deg in 2 s (test above).
    assert max(abs(h) for h in headings) < 2.0
    assert abs(headings[-1]) < 1.0


def test_turning_by_hand_releases_the_hold():
    headings = drive_by_hand(turn_at=(1.0, 1.5), seconds=3.0)
    turned = headings[int(1.5 / 0.02)]
    assert turned < -5  # the turn (right) happened
    # Afterwards, the new heading is held (not pulled back to 0).
    assert abs(headings[-1] - turned) < 3.0
