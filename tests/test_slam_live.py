import asyncio
import math

import numpy as np
import pytest
from test_slam_log import MARKER, STOP, drive

from pyrobot.config import Config
from pyrobot.mapping import Pose
from pyrobot.slam_live import CHI2_95, LiveGraph, ellipse
from pyrobot.slam_log import log_from_rows


async def directly(fn, *args):
    return fn(*args)


def feed(graph, rows, pose):
    for r in rows:
        graph.row(r["t"], r["left"], r["right"], r["heading"], pose)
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
    long, short, deg = ellipse(R @ np.diag([0.04, 0.01]) @ R.T, turn=math.radians(20))
    assert (long, short) == pytest.approx((0.2 * math.sqrt(CHI2_95), 0.1 * math.sqrt(CHI2_95)), abs=1e-3)
    assert deg % 180 == pytest.approx(50, abs=0.1)
