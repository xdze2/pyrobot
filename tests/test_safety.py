"""Failures must end with the robot stopped, and the server still alive."""

import asyncio
import math
import sys
import time
from unittest.mock import MagicMock

import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

import pyrobot.server as server
from pyrobot.config import Config
from pyrobot.control import Scan, Turn
from pyrobot.hardware import Hardware, create_hardware
from pyrobot.hardware.imu import Imu, ImuState
from pyrobot.hardware.sim import SimMotors
from pyrobot.mapping import Mapper, Pose
from pyrobot.navigation import Plan, Route, plan_path
from pyrobot.robot import Robot
from test_mapping import MARK, anchored_mapper, scan_at, sighting
from test_robot import FakeClock

NOTHING = {"distance": [0] * 64, "valid": [False] * 64}


class FreshImu:
    def __init__(self, t=math.inf):
        self.state = ImuState(t, calibrated=True)

    def start(self): ...
    def stop(self): ...
    def set_motors_stopped(self, stopped): ...


def turning_robot(imu=None):
    clock, motors, done = FakeClock(), SimMotors(), []
    robot = Robot(motors, Config(), clock=clock, imu=imu or FreshImu())
    robot.on_goal_done = done.append
    robot.start_goal(Turn(target=90))
    robot.control_step()
    assert motors.right > 0
    return robot, clock, motors, done


# -- goals --------------------------------------------------------------------


def test_goal_stops_when_its_owner_goes_silent():
    class Endless:
        kind, target = "endless", 0.0

        def update(self, *args):
            return (0.3, 0.3)

    robot, clock, motors, done = turning_robot()
    robot.start_goal(Endless())
    for clock.now in (0.5, 1.0, 1.5, 2.0):
        robot.heartbeat()
        robot.control_step()
        assert not robot.check_watchdog()
    assert motors.left > 0
    for clock.now in (2.5, 3.0, 3.1):
        robot.control_step()
        robot.check_watchdog()
    assert (motors.left, motors.right) == (0, 0)
    assert done[-1]["status"] == "connection lost"


def test_watchdog_stops_a_goal_without_control_loop():
    robot, clock, motors, done = turning_robot()
    clock.now = 1.1
    robot.heartbeat()
    assert robot.check_watchdog()
    assert (motors.left, motors.right) == (0, 0)
    assert done[-1]["status"] == "control loop stopped"


def test_control_loop_survives_a_crashing_goal():
    class Crash:
        kind, target = "crash", 0.0

        def update(self, *args):
            raise ValueError

    robot, _, motors, done = turning_robot()
    robot.goal = Crash()

    async def run():
        task = asyncio.create_task(robot.control_loop())
        await asyncio.sleep(0.05)
        assert not task.done()
        task.cancel()

    asyncio.run(run())
    assert robot.goal is None and (motors.left, motors.right) == (0, 0)
    assert done[-1]["status"] == "error"


def test_failing_goal_report_does_not_prevent_the_stop():
    robot, _, motors, _ = turning_robot()
    robot.on_goal_done = MagicMock(side_effect=ValueError)
    robot.stop()
    assert robot.goal is None and (motors.left, motors.right) == (0, 0)


# -- sensors ------------------------------------------------------------------


def test_goal_stops_when_the_heading_is_frozen():
    robot, clock, motors, done = turning_robot(FreshImu(t=0.0))
    clock.now = 0.35
    robot.control_step()
    assert (motors.left, motors.right) == (0, 0)
    assert done[-1]["status"] == "imu lost"
    with pytest.raises(RuntimeError):
        robot.start_goal(Turn(target=0))


def test_motors_still_reads_the_shared_time_once():
    class Racy(Imu):
        reads = 0

        def __init__(self):
            pass

        @property
        def _still_since(self):  # cleared by the event loop after one read
            self.reads += 1
            return 1.0 if self.reads == 1 else None

    assert Racy()._motors_still(2.0)


def test_tof_thread_survives_a_read_error(monkeypatch):
    lib = MagicMock(STATUS_RANGE_VALID=5, STATUS_RANGE_VALID_LARGE_PULSE=9)
    good = MagicMock(distance_mm=[[100] * 64], target_status=[[5] * 64])
    reads = iter([OSError("i2c"), RuntimeError("i2c")])
    lib.VL53L5CX.return_value.data_ready.return_value = True

    def get_data():
        error = next(reads, None)
        if error:
            raise error
        return good

    lib.VL53L5CX.return_value.get_data.side_effect = get_data
    monkeypatch.setitem(sys.modules, "vl53l5cx_ctypes", lib)
    monkeypatch.delitem(sys.modules, "pyrobot.hardware.tof", raising=False)
    from pyrobot.hardware.tof import Tof

    frames, tof = [], Tof(Config())

    def on_frame(frame):
        frames.append(frame)
        tof._running = False

    tof._running = True
    tof._run(on_frame)
    sys.modules.pop("pyrobot.hardware.tof")  # bound to the fake library
    assert frames[0]["distance"] == [100] * 64


def test_route_stops_without_tof():
    route = Route(Mapper(Config()), [(1.0, 0.0)])
    for k in range(6):
        route.on_tof(NOTHING)
        assert route.update(0.0, 0.0, k * 0.1) is not None
    assert route.update(0.0, 0.0, 0.9) is not None
    assert route.update(0.0, 0.0, 1.1) is None
    assert route.result["status"] == "no tof"


# -- position on the map ------------------------------------------------------


def test_carried_robot_is_lost_until_a_marker_is_seen():
    cfg = Config()
    mapper = anchored_mapper(cfg)
    mapper.carried()
    assert not mapper.localized
    truth = Pose(0.4, -0.5, 30.0)
    e = mapper.see_marker(7, imu_heading=0.0, **sighting(cfg, truth, *MARK))
    assert e["action"] == "located" and mapper.localized and 7 in mapper.landmarks
    assert (mapper.x, mapper.y) == (pytest.approx(0.4), pytest.approx(-0.5))


def test_carried_before_mapping_starts_over():
    mapper = Mapper(Config())
    mapper.x = 0.7
    mapper.carried()
    assert mapper.localized and mapper.x == 0.0  # a first scan must still work


def test_marker_is_believed_after_a_long_drive():
    cfg = Config()
    mapper = anchored_mapper(cfg)
    mapper.moved(Mapper.TRUSTED_M + 0.5, 0.0)
    mapper.x, mapper.y = 0.5, 0.0  # dead reckoning, 50 cm wrong
    seen = sighting(cfg, Pose(0.0, 0.0, 0.0), *MARK)
    for _ in range(Mapper.MOVED_AFTER):
        e = mapper.see_marker(7, imu_heading=0.0, **seen)
    assert e["action"] == "lost" and 7 in mapper.landmarks
    assert mapper.see_marker(7, imu_heading=0.0, **seen)["action"] == "located"
    assert mapper.x == pytest.approx(0.0)


def test_route_stops_when_the_position_is_lost():
    cfg = Config()
    mapper = anchored_mapper(cfg)
    route = Route(mapper, [(1.0, 0.0)], cfg)
    assert route.update(0.0, 0.0, 0.0) is not None
    mapper.carried()
    assert route.update(0.0, 0.0, 0.1) is None
    assert route.result["status"] == "position lost"


# -- planning -----------------------------------------------------------------


@pytest.mark.parametrize("offset", [0.04, 0.06, 0.08, 0.10, 0.15])
@pytest.mark.parametrize("diagonal", [False, True])
def test_no_path_through_a_wall_next_to_the_robot(offset, diagonal):
    cfg = Config()
    mapper = Mapper(cfg)
    grid = mapper.grid
    grid.logodds[:] = -2
    for k in range(grid.size):
        col = grid.size // 2 + round(offset / grid.cell)
        if diagonal:
            col += round(offset / grid.cell) + grid.size // 2 - k
        if 0 <= col < grid.size:
            grid.logodds[k, col] = 4
    goal = (1.0, 1.0) if diagonal else (1.0, 0.0)
    assert plan_path(mapper, (0.0, 0.0), goal) == "no path"
    # It can still leave from that close to the wall, on its own side.
    assert isinstance(plan_path(mapper, (0.0, 0.0), (-1.0, -0.5)), Plan)


# -- server -------------------------------------------------------------------


def wait_for(condition, seconds=3.0):
    deadline = time.monotonic() + seconds
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.01)
    return condition()


def sim_app(cfg):
    hw = create_hardware(cfg, sim=True)
    hw.camera = None
    return server.create_app(cfg, hw), hw


def test_server_stops_a_goal_without_pings():
    cfg = Config(contact_timeout_s=0.3)
    app, hw = sim_app(cfg)
    robot = app.state.robot
    with TestClient(app) as client, client.websocket_connect("/ws") as ws:
        ws.send_json({"type": "scan"})
        assert wait_for(lambda: isinstance(robot.goal, Scan))
        with client.websocket_connect("/ws") as other:  # not the owner
            deadline = time.monotonic() + 2
            while robot.goal is not None and time.monotonic() < deadline:
                other.send_json({"type": "ping"})
                time.sleep(0.05)
            assert robot.goal is None
            assert (hw.motors.left, hw.motors.right) == (0, 0)
            assert robot.watchdog_stops == 1


@pytest.mark.parametrize("command", ["map_reset", "reset_heading"])
def test_changing_coordinates_cancels_the_goal(command):
    app, hw = sim_app(Config())
    robot = app.state.robot
    with TestClient(app) as client, client.websocket_connect("/ws") as ws:
        ws.send_json({"type": "scan"})
        assert wait_for(lambda: isinstance(robot.goal, Scan))
        ws.send_json({"type": command})
        assert wait_for(lambda: robot.goal is None, 0.5)
        assert (hw.motors.left, hw.motors.right) == (0, 0)


def test_receive_after_a_failed_send_ends_the_connection():
    """A failed send closes the connection; receive_text() then raises
    RuntimeError every time, which must not be retried."""
    app = server.create_app(Config(), Hardware(SimMotors(), None, None))
    endpoint = next(r.endpoint for r in app.routes if getattr(r, "path", "") == "/ws")

    class Closed:
        receives = 0

        async def accept(self): ...
        async def send_text(self, text): ...

        async def receive_text(self):
            self.receives += 1
            if self.receives > 1:
                raise WebSocketDisconnect  # (ends the test if retried)
            raise RuntimeError("WebSocket is not connected")

    ws = Closed()
    asyncio.run(endpoint(ws))
    assert ws.receives == 1
    assert not app.state.hub.clients


def test_lifting_the_robot_loses_its_position(tmp_path):
    cfg = Config(map_file=str(tmp_path / "map.npz"))
    mapper = Mapper(cfg)
    mapper.add_scan(scan_at(Pose(), cfg))
    imu = FreshImu()
    hw = Hardware(SimMotors(), None, None, imu)
    created = []
    original = server.Mapper
    server.Mapper = lambda c: created.append(original(c)) or created[-1]
    try:
        app = server.create_app(cfg, hw)
    finally:
        server.Mapper = original
    live = created[0]
    live.grid.logodds[:] = mapper.grid.logodds
    with TestClient(app):
        assert live.localized
        imu.state = ImuState(math.inf, calibrated=True, handled=True)
        assert wait_for(lambda: not live.localized)


@pytest.mark.parametrize("damage", ["empty", "truncated", "garbage"])
def test_server_starts_with_a_damaged_map(tmp_path, damage):
    path = tmp_path / "map.npz"
    cfg = Config(map_file=str(path))
    Mapper(cfg).save(path, 0.0)
    raw = path.read_bytes()
    broken = {"empty": b"", "truncated": raw[: len(raw) // 2], "garbage": b"x" * 500}[damage]
    path.write_bytes(broken)
    app = server.create_app(cfg, Hardware(SimMotors(), None, None))
    with TestClient(app) as client:
        assert client.get("/").status_code == 200
    assert (tmp_path / "map.npz.bad").read_bytes() == broken


@pytest.mark.parametrize(
    "bearing, distance, blocked",
    [
        (0.0, 0.18, True),
        (18.7, 0.19, True),  # in front of the left wheel
        (-19.9, 0.19, True),  # ... and the right one
        (0.0, 0.25, False),  # still far
        (40.0, 0.19, False),  # beside the robot's path
    ],
)
def test_route_stops_for_anything_in_front_of_the_robot(monkeypatch, bearing, distance, blocked):
    import pyrobot.navigation as navigation
    from pyrobot.mapping import Ray, Reading

    route = Route(Mapper(Config()), [(1.0, 0.0)])
    route.update(0.0, 0.0, 0.0)  # starts a straight leg
    reading = Reading([Ray(bearing, distance)], [])
    monkeypatch.setattr(navigation, "analyse_reading", lambda *args: reading)
    route.on_tof(NOTHING)
    assert (route.update(0.0, 0.0, 0.1) is None) == blocked
