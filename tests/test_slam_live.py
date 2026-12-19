import asyncio
import math

import numpy as np
import pytest
from test_slam_log import MARKER, STOP, drive

from pyrobot.config import Config
from pyrobot.mapping import Mapper, Pose
from pyrobot.slam import Known
from pyrobot.slam_live import CHI2_95, LiveGraph, ellipse
from pyrobot.slam_log import log_from_rows


async def directly(fn, *args):
    return fn(*args)


def feed(graph, rows, pose, known={}):
    for r in rows:
        graph.row(r["t"], r["left"], r["right"], r["heading"], pose, known)
        if "markers" in r:
            graph.frame(r["markers"]["t"], r["markers"]["seen"])


def test_drawn_from_the_robots_place_on_the_map():
    """Started at (1, 2) facing the map's +y: ahead is +y, left is -x."""
    graph = LiveGraph(Config())
    rows, _ = drive([STOP, (1, 1, 0, 2.0), STOP])
    feed(graph, rows, Pose(1, 2, 90))
    assert asyncio.run(graph.update(directly))
    g = graph.message
    assert len(g["stops"]) == 2
    moved = log_from_rows(rows).moves[0][0]
    assert (g["stops"][1]["x"], g["stops"][1]["y"]) == pytest.approx((1, 2 + moved), abs=0.01)
    assert (g["markers"][0]["x"], g["markers"][0]["y"]) == pytest.approx(
        (1 - MARKER[1], 2 + MARKER[0]), abs=0.01)
    assert g["sightings"] == [[0, 24], [1, 24]]
    assert not asyncio.run(graph.update(directly))  # nothing new


def test_cleared_while_solving():
    graph = LiveGraph(Config())
    feed(graph, drive([STOP, (1, 1, 0, 1.0), STOP])[0], Pose())

    async def clear_meanwhile(fn, *args):
        graph.clear()
        return fn(*args)

    assert not asyncio.run(graph.update(clear_meanwhile))
    assert graph.message["stops"] == []


def test_failure_is_reported_and_not_fatal():
    graph = LiveGraph(Config())
    feed(graph, drive([STOP])[0], Pose())

    async def fail(fn, *args):
        raise np.linalg.LinAlgError("Singular matrix")

    assert asyncio.run(graph.update(fail))
    assert "not solved" in graph.message["status"]


def test_ellipse_axes_and_direction():
    a = math.radians(30)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    long, short, deg = ellipse(R @ np.diag([0.04, 0.01]) @ R.T)
    assert (long, short) == pytest.approx((0.2 * math.sqrt(CHI2_95), 0.1 * math.sqrt(CHI2_95)), abs=1e-3)
    assert deg % 180 == pytest.approx(30, abs=0.1)


def on_map(pose, point):
    a = math.radians(pose.heading)
    return (pose.x + point[0] * math.cos(a) - point[1] * math.sin(a),
            pose.y + point[0] * math.sin(a) + point[1] * math.cos(a))


def test_position_includes_the_move_since_the_last_stop():
    graph, start = LiveGraph(Config()), Pose(1, 2, 90)
    rows, end = drive([STOP, (-0.6, 0.6, 45, 1.0), STOP, (1, 1, 0, 2.0)])  # still moving
    feed(graph, rows, start)
    assert asyncio.run(graph.update(directly))
    x, y, offset = graph.position()
    assert (x, y) == pytest.approx(on_map(start, end), abs=0.01)
    assert offset + rows[-1]["heading"] == pytest.approx(90 + math.degrees(end[2]), abs=1)


def test_known_markers_correct_a_wrong_start():
    """Located 15 cm and 6 deg off: two saved markers put it right."""
    truth, wrong = Pose(1, 2, 90), Pose(1.1, 1.89, 96)
    second = (1.5, -0.6)
    rows, _ = drive([STOP])
    others, _ = drive([STOP], marker=second)
    for r, o in zip(rows, others):
        if "markers" in r:
            r["markers"]["seen"].append(o["markers"]["seen"][0] | {"id": 46})
    known = {k: Known(*on_map(truth, p), 0.02) for k, p in ((24, MARKER), (46, second))}
    graph = LiveGraph(Config())
    feed(graph, rows, wrong, known)
    assert asyncio.run(graph.update(directly))
    x, y, offset = graph.position()
    assert (x, y) == pytest.approx((1, 2), abs=0.03)
    assert offset + rows[0]["heading"] == pytest.approx(90, abs=1.5)


def test_a_marker_that_moved_is_not_trusted():
    graph = LiveGraph(Config())
    rows, _ = drive([STOP, (1, 1, 0, 2.0), STOP])
    for r in rows[100:]:
        if "markers" in r:
            r["markers"]["seen"][0]["right"] += 0.6
    feed(graph, rows, Pose())
    assert asyncio.run(graph.update(directly))
    assert graph.position() is None and graph.markers() == {}
    assert "disagree" in graph.message["status"]


def test_a_matched_scan_is_a_measurement():
    """No marker: the scan says 4 cm further than the dead reckoning."""
    rows, end = drive([STOP, (1, 1, 0, 2.0), STOP], marker=(-5, 0))
    for r in rows:
        r.pop("markers", None)
    graph = LiveGraph(Config())
    feed(graph, rows[:-50], Pose())
    graph.fix(end[0] + 0.04, end[1], -30.0)
    feed(graph, rows[-50:], Pose())
    assert asyncio.run(graph.update(directly))
    assert end[0] + 0.01 < graph.position()[0] < end[0] + 0.04


def test_the_map_keeps_the_graphs_markers(tmp_path):
    cfg = Config()
    mapper = Mapper(cfg)
    for _ in range(5):
        mapper.see_marker(24, 1.0, 0.0, 0.0)
    mapper.from_graph(0.1, 0.2, 5.0, {24: Known(1.1, 0.3, 0.03), 9: Known(0, 0, 0.1)})
    assert (mapper.x, mapper.y, mapper.heading_offset) == (0.1, 0.2, 5.0)
    mapper.save(tmp_path / "map.npz", 0.0)
    later = Mapper(cfg)
    assert later.load(tmp_path / "map.npz", 0.0)
    mark = later.landmarks[24]
    assert (mark.x, mark.y, mark.sigma) == (1.1, 0.3, 0.03)
    assert set(later.landmarks) == {24}  # without the way it faces, it can not locate


def test_a_full_graph_goes_on_in_a_new_one(monkeypatch):
    monkeypatch.setattr("pyrobot.slam_live.MAX_STOPS", 2)
    graph = LiveGraph(Config())
    rows, _ = drive([STOP, (1, 1, 0, 1.0), STOP, (1, 1, 0, 1.0), STOP])
    feed(graph, rows, Pose(), {24: Known(*MARKER, 0.03)})
    assert asyncio.run(graph.update(directly))
    assert len(graph.message["stops"]) == 1
