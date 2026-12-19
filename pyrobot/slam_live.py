"""The graph of slam.py, built and solved while the robot drives.

It gives the robot its position on the map: after each solution, the latest
stop's, plus the dead reckoning since. Its markers are saved with the map;
when the graph starts again (robot lifted, restart...), they come back as
priors, and the starting position is only roughly known.
"""

import logging
import math

import numpy as np

from pyrobot.config import Config
from pyrobot.mapping import Pose
from pyrobot.slam import Known, Log, Noise, Solution, solve_nonlinear
from pyrobot.slam_log import LogBuilder

log = logging.getLogger(__name__)

CHI2_95 = 5.991  # 95 % of a 2D Gaussian is within this (squared sigmas)
MAX_STOPS = 150  # then a new graph: the time to solve grows fast
# Above this cost / dof something is wrong (a marker moved, the wheels
# slipped...): the position is not corrected.
MAX_REDUCED_COST = 3.0
MIN_KNOWN_SIGMA_M = 0.02  # never surer than this of a saved marker
# The start, on a map with markers: located by a single one (its angle is
# noisy), or going on after MAX_STOPS.
LOCATED = Noise(start=0.30, start_turn=math.radians(15))
GOING_ON = Noise(start=0.05, start_turn=math.radians(3))


def ellipse(cov: np.ndarray) -> list[float]:
    """95 % ellipse: half axes (m, longest first) and the direction of the
    longest (deg, CCW from the map's x)."""
    values, vectors = np.linalg.eigh(cov)  # smallest first
    short, long = np.sqrt(CHI2_95 * np.maximum(values, 0))
    angle = math.atan2(vectors[1, 1], vectors[0, 1])
    return [round(float(long), 4), round(float(short), 4), round(math.degrees(angle), 1)]


class LiveGraph:
    def __init__(self, cfg: Config):
        self._cfg = cfg
        self.clear()

    def clear(self, noise: Noise = LOCATED) -> None:
        """Start over: the path was cut (lifted, new map, heading reset...)."""
        self._builder: LogBuilder | None = None
        self._noise = noise  # if there are known markers; else the start is exact
        self._start: Pose | None = None  # of the first stop, on the map
        self._known: dict[int, Known] = {}
        self._solved = 0  # the builder's version in the solution
        self._solution: Solution | None = None
        self.message = {"type": "graph", "stops": [], "markers": [], "sightings": [], "status": ""}

    @property
    def active(self) -> bool:
        return self._builder is not None

    @property
    def trusted(self) -> bool:
        """The graph has a solution, and its measurements agree."""
        s = self._solution
        return s is not None and (s.dof == 0 or s.reduced_cost <= MAX_REDUCED_COST)

    def row(self, t: float, left: float, right: float, heading: float, pose: Pose,
            known: dict[int, Known]) -> None:
        """Robot state at time t, its position and the markers on the map."""
        if self._builder is not None and len(self._builder.stops) >= MAX_STOPS and (left or right):
            self.clear(GOING_ON)
        if self._builder is None:
            self._builder = LogBuilder(self._cfg)
        self._builder.row(t, left, right, heading)
        if self._start is None and self._builder.stops:
            self._start = pose
            self._known = {
                k: Known(m.x, m.y, max(m.sigma, MIN_KNOWN_SIGMA_M)) for k, m in known.items()
            }

    def frame(self, t: float, seen: list[dict]) -> None:
        if self._builder is not None:
            self._builder.frame(t, seen)

    def fix(self, x: float, y: float, heading_offset: float) -> None:
        """A scan just placed the robot on the map."""
        if self._builder is not None:
            self._builder.fix(x, y, heading_offset)

    async def update(self, run) -> bool:
        """Solve again if there is something new. `run(fn, *args)` runs it
        in another thread. True if the message changed."""
        builder, start = self._builder, self._start
        if builder is None or start is None or builder.version == self._solved:
            return False
        version, measured = builder.version, builder.log(start, self._known)
        # Nothing to place the start against: it defines the map.
        noise = self._noise if self._known or measured.fixes else Noise()
        try:
            solution = await run(solve_nonlinear, measured, noise)
        except (RuntimeError, np.linalg.LinAlgError) as e:
            log.warning("graph not solved: %s", e)
            solution, message = None, self.message | {"status": f"not solved: {e}"}
        else:
            message = graph_message(measured, solution)
        if self._builder is not builder:  # cleared meanwhile
            return False
        self._solved, self._solution = version, solution
        if solution is not None and not self.trusted:
            message["status"] = "measurements disagree: not used"
        self.message = message
        return True

    def position(self) -> tuple[float, float, float] | None:
        """The robot on the map now: x, y, and the map heading minus the
        gyro's (deg). None if the graph can not tell."""
        if not self.trusted:
            return None
        k = len(self._solution.poses) - 1  # there may be newer stops
        x, y, heading = self._solution.poses[k]
        stop, now = self._builder.stops[k], self._builder.odometer
        offset = heading - stop.heading
        c, s = math.cos(offset), math.sin(offset)
        dx, dy = now[0] - stop.x, now[1] - stop.y
        return float(x + c * dx - s * dy), float(y + s * dx + c * dy), math.degrees(offset)

    def markers(self) -> dict[int, Known]:
        """The markers, to keep on the map; none if the graph is not trusted."""
        if not self.trusted:
            return {}
        s = self._solution
        return {
            k: Known(float(m[0]), float(m[1]), math.sqrt(np.linalg.eigvalsh(s.marker_cov[k])[-1]))
            for k, m in s.markers.items()
        }


def graph_message(measured: Log, s: Solution) -> dict:
    def place(point, cov) -> dict:
        return {"x": round(float(point[0]), 4), "y": round(float(point[1]), 4), "ellipse": ellipse(cov)}

    return {
        "type": "graph",
        "stops": [place(pose, cov) for pose, cov in zip(s.poses, s.pose_cov)],
        "markers": [place(m, s.marker_cov[k]) | {"id": k} for k, m in s.markers.items()],
        "sightings": [[v.stop, v.marker] for v in measured.sightings],
        # About 1 when the sigmas agree with the data; nothing to check at 0 dof.
        "reduced_cost": round(s.reduced_cost, 2) if s.dof else None,
        "dof": s.dof,
        "status": "",
    }
