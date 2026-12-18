import math

import pytest

from pyrobot.config import Config
from pyrobot.mapping import Mapper, Pose
from pyrobot.navigation import Route, plan_path
from test_mapping import scan_at


def mapped_room():
    cfg = Config()
    mapper = Mapper(cfg)
    for x in (0.0, 0.4):  # two scans to see around the box
        mapper.x = x
        mapper.add_scan(scan_at(Pose(x, 0, 0), cfg), match=False)
    return mapper


def test_plan_goes_around_the_box():
    mapper = mapped_room()
    # The box (0.6..0.9, 0.3..0.5) is between the start and the goal.
    plan = plan_path(mapper, (0.4, 0.4), (1.2, 0.4))
    assert not isinstance(plan, str), plan
    assert plan.waypoints[-1] == (1.2, 0.4)
    assert plan.length > 0.85  # longer than straight through (0.8)
    # No straight leg crosses the box.
    pts = [(0.4, 0.4)] + plan.waypoints
    for a, b in zip(pts, pts[1:]):
        for t in [k / 50 for k in range(51)]:
            x, y = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
            assert not (0.55 < x < 0.95 and 0.25 < y < 0.55)


def test_plan_refuses_goals_in_obstacles():
    mapper = mapped_room()
    assert plan_path(mapper, (0.0, 0.0), (1.6, 0.0)) == "too close to an obstacle"  # the wall
    assert plan_path(mapper, (0.0, 0.0), (9.0, 0.0)) == "outside the map"


def test_route_drives_to_the_goal():
    from test_control import DriveModel

    cfg = Config()
    mapper = Mapper(cfg)
    model = DriveModel(0.0, weak=0.2)
    route = Route(mapper, [(0.3, 0.25)], cfg)
    t, dt = 0.0, 0.02
    while t < 60:
        route.on_tof({"distance": [0] * 64, "valid": [False] * 64})  # nothing in sight
        out = route.update(model.heading, model.rate, t)
        if out is None:
            break
        for _ in range(4):
            model.step(*out, dt / 4)
        mapper.odometry(*out, model.heading, dt)  # the tracked position
        t += dt
    assert route.result["status"] == "done"
    # Tracked position at the goal; the real one off by the weak wheel's
    # effect on the speed estimate only.
    assert math.dist((mapper.x, mapper.y), (0.3, 0.25)) < 0.05
    assert math.dist((model.x, model.y), (0.3, 0.25)) < 0.08


def test_route_stops_when_blocked():
    from test_mapping import fake_reading
    import test_mapping

    cfg = Config()
    mapper = Mapper(cfg)
    route = Route(mapper, [(1.0, 0.0)], cfg)
    route.update(0.0, 0.0, 0.0)  # starts a straight leg
    saved = test_mapping.BOX
    test_mapping.BOX = (0.12, -0.3, 0.3, 0.3)  # something appears 10 cm ahead
    try:
        route.on_tof(dict(zip(("distance", "valid"), fake_reading(Pose(), cfg))))
    finally:
        test_mapping.BOX = saved
    assert route.update(0.0, 0.0, 0.1) is None
    assert route.result["status"] == "blocked"
