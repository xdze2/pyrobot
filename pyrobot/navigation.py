"""Go to a point of the map: plan a path on the grid, then follow it with
turns and short straight drives, re-aiming from the tracked position.

Planning (A*) runs on a coarser copy of the grid (5 cm cells):
- forbidden: obstacles grown by the robot's half-width;
- discouraged: near obstacles (keeps a margin when there is room);
- allowed but costly: unknown cells (lets you send it exploring);
- covered cells (under a bed) are free: the robot fits under.
"""

import heapq
import math
from dataclasses import dataclass, field

import numpy as np

from pyrobot.config import Config
from pyrobot.control import Straight, Turn, wrap180
from pyrobot.mapping import Mapper, analyse_reading

PLAN_CELL_M = 0.05
HALF_WIDTH_M = 0.08  # wheels 12 cm apart + tyres
SIDE_MARGIN_M = 0.01  # on each side, for the stop in front of obstacles
MARGIN_M = 0.15  # preferred distance from obstacles
NEAR_COST, UNKNOWN_COST = 6.0, 2.0


def _grow(mask: np.ndarray, radius_cells: float) -> np.ndarray:
    out = mask.copy()
    r = int(math.ceil(radius_cells))
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy <= radius_cells * radius_cells and (dx or dy):
                out |= np.roll(np.roll(mask, dy, axis=0), dx, axis=1)
    return out


@dataclass
class Plan:
    waypoints: list[tuple[float, float]]  # map metres, excluding the start
    length: float


def plan_path(mapper: Mapper, start: tuple[float, float], goal: tuple[float, float]):
    """A path from `start` to `goal` (map metres), or a reason string."""
    grid = mapper.grid
    k = int(round(PLAN_CELL_M / grid.cell))
    n = grid.size // k
    lo = grid.logodds[: n * k, : n * k].reshape(n, k, n, k)
    occupied = (lo > 0.5).any(axis=(1, 3))
    unknown = (np.abs(lo) < 0.3).all(axis=(1, 3))
    forbidden = _grow(occupied, HALF_WIDTH_M / PLAN_CELL_M)
    near = _grow(occupied, MARGIN_M / PLAN_CELL_M) & ~forbidden

    def cell(p):
        return (int(math.floor(p[1] / PLAN_CELL_M)) + n // 2, int(math.floor(p[0] / PLAN_CELL_M)) + n // 2)

    s, g = cell(start), cell(goal)
    if not (0 <= g[0] < n and 0 <= g[1] < n):
        return "outside the map"
    if forbidden[g]:
        return "too close to an obstacle"
    # The robot may already stand within the grown zone (near a wall).
    rr, cc = np.ogrid[:n, :n]
    # Only that margin is lifted: the obstacles themselves stay.
    forbidden &= occupied | (
        (rr - s[0]) ** 2 + (cc - s[1]) ** 2 > (HALF_WIDTH_M / PLAN_CELL_M + 1) ** 2)

    def cuts_corner(a, b):  # diagonal step touching an obstacle
        return a[0] != b[0] and a[1] != b[1] and (occupied[a[0], b[1]] or occupied[b[0], a[1]])

    cost = 1.0 + NEAR_COST * near + UNKNOWN_COST * unknown
    steps = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
    best = {s: 0.0}
    came: dict = {}
    todo = [(0.0, s)]
    while todo:
        _, c = heapq.heappop(todo)
        if c == g:
            break
        for dr, dc, w in steps:
            nb = (c[0] + dr, c[1] + dc)
            if not (0 <= nb[0] < n and 0 <= nb[1] < n) or forbidden[nb]:
                continue
            if cuts_corner(c, nb):
                continue
            d = best[c] + w * cost[nb]
            if d < best.get(nb, math.inf):
                best[nb], came[nb] = d, c
                h = math.hypot(nb[0] - g[0], nb[1] - g[1])
                heapq.heappush(todo, (d + h, nb))
    if g not in best:
        return "no path"
    cells = [g]
    while cells[-1] != s:
        cells.append(came[cells[-1]])
    cells.reverse()

    def world(c):
        return ((c[1] - n // 2 + 0.5) * PLAN_CELL_M, (c[0] - n // 2 + 0.5) * PLAN_CELL_M)

    def clear(a, b):  # straight line a -> b avoids forbidden and near cells
        steps_n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2) + 1
        prev = a
        for t in np.linspace(0, 1, steps_n):
            c = (int(round(a[0] + t * (b[0] - a[0]))), int(round(a[1] + t * (b[1] - a[1]))))
            if forbidden[c] or (near[c] and not near[a]) or cuts_corner(prev, c):
                return False
            prev = c
        return True

    # Keep only the corners: the farthest cell reachable in a straight line.
    waypoints, i = [], 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not clear(cells[i], cells[j]):
            j -= 1
        waypoints.append(world(cells[j]))
        i = j
    waypoints[-1] = goal  # the exact point asked for
    pts = [start] + waypoints
    length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    return Plan(waypoints, length)


@dataclass
class Route:
    """Follow waypoints: turn towards the next one, drive straight (at most
    `leg_m`), re-aim from the tracked position, until within `arrive_m`."""

    mapper: Mapper
    waypoints: list[tuple[float, float]]
    cfg: Config = field(default_factory=Config)
    leg_m: float = 0.5
    arrive_m: float = 0.05
    aim_deg: float = 8.0  # turn first if the heading is off by more
    stop_ahead_m: float = 0.20  # obstacle this close ahead: stop
    tof_timeout_s: float = 0.5  # no ToF frame for this long: blind, stop
    timeout_s: float = 120.0
    kind: str = "route"

    result: dict | None = None
    _sub: object = None
    _start_t: float | None = None
    _blocked: bool = False
    _tof_seen: bool = False  # a frame arrived since the last update
    _tof_t: float = 0.0

    @property
    def target(self) -> float:
        return float(len(self.waypoints))

    def progress(self) -> dict:
        return {"waypoints_left": len(self.waypoints)}

    def on_tof(self, frame: dict) -> None:
        self._tof_seen = True
        if not isinstance(self._sub, Straight) or self._sub.distance <= 0:
            return
        reading = analyse_reading(frame["distance"], frame["valid"], self.cfg)
        for ray in reading.rays:
            a = math.radians(ray.bearing)
            ahead, side = ray.range * math.cos(a), abs(ray.range * math.sin(a))
            if ray.hit and ahead < self.stop_ahead_m and side < HALF_WIDTH_M + SIDE_MARGIN_M:
                self._blocked = True

    def update(self, heading: float, rate: float, t: float):
        if self._start_t is None:
            self._start_t = self._tof_t = t
        if self._tof_seen:
            self._tof_seen, self._tof_t = False, t
        if self._blocked:
            return self._finish(t, "blocked")
        if t - self._tof_t > self.tof_timeout_s:
            return self._finish(t, "no tof")
        if not self.mapper.localized:
            return self._finish(t, "position lost")
        if t - self._start_t > self.timeout_s:
            return self._finish(t, "timeout")
        if self._sub is None:
            pose = self.mapper.pose(heading)
            while self.waypoints and math.dist((pose.x, pose.y), self.waypoints[0]) < self.arrive_m:
                self.waypoints.pop(0)
            if not self.waypoints:
                return self._finish(t, "done")
            wx, wy = self.waypoints[0]
            dist = math.dist((pose.x, pose.y), (wx, wy))
            bearing = math.degrees(math.atan2(wy - pose.y, wx - pose.x))
            imu_target = bearing - self.mapper.heading_offset  # map -> IMU heading
            if abs(wrap180(imu_target - heading)) > self.aim_deg:
                self._sub = Turn(target=imu_target)
            else:
                self._sub = Straight(min(dist, self.leg_m), imu_target)
        out = self._sub.update(heading, rate, t)
        if out is not None:
            return out
        status = self._sub.result["status"]
        self._sub = None
        if status != "done":
            return self._finish(t, f"stopped: {status}")
        return (0.0, 0.0)

    def _finish(self, t: float, status: str) -> None:
        pose = self.mapper.pose(0.0)
        self.result = {
            "kind": self.kind,
            "status": status,
            "target": self.target,
            "waypoints_left": len(self.waypoints),
            "duration": round(t - (self._start_t or t), 1),
            "position": [round(pose.x, 3), round(pose.y, 3)],
        }
        return None
