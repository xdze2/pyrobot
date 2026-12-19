"""The graph of slam.py, built and solved while the robot drives.

Only shown on the page: it does not correct the robot's position, which
still comes from mapping.py. It is drawn on the same map, from the position
the robot had there at the first stop; from then on the two are independent.
"""

import logging
import math

import numpy as np

from pyrobot.config import Config
from pyrobot.mapping import Pose
from pyrobot.slam import Log, Solution, rotation, solve_nonlinear
from pyrobot.slam_log import LogBuilder

log = logging.getLogger(__name__)

CHI2_95 = 5.991  # 95 % of a 2D Gaussian is within this (squared sigmas)
MAX_STOPS = 150  # the time to solve grows fast with the number of stops


def ellipse(cov: np.ndarray, turn: float) -> list[float]:
    """95 % ellipse: half axes (m, longest first) and the direction of the
    longest (deg, CCW from the map's x), after turning it by `turn` (rad)."""
    values, vectors = np.linalg.eigh(cov)  # smallest first
    short, long = np.sqrt(CHI2_95 * np.maximum(values, 0))
    angle = math.atan2(vectors[1, 1], vectors[0, 1]) + turn
    return [round(float(long), 4), round(float(short), 4), round(math.degrees(angle), 1)]


class LiveGraph:
    def __init__(self, cfg: Config):
        self._cfg = cfg
        self.clear()

    def clear(self) -> None:
        """Start over: the path was cut (lifted, new map, heading reset...)."""
        self._builder: LogBuilder | None = None
        self._start: Pose | None = None  # of the first stop, on the map
        self._solved = 0  # the builder's version in the message
        self.message = {"type": "graph", "stops": [], "markers": [], "sightings": [], "status": ""}

    @property
    def active(self) -> bool:
        return self._builder is not None

    def row(self, t: float, left: float, right: float, heading: float, pose: Pose) -> None:
        """Robot state at time t, and its position on the map."""
        if self._builder is None:
            self._builder = LogBuilder(self._cfg)
        if len(self._builder.stops) >= MAX_STOPS:
            return
        self._builder.row(t, left, right, heading)
        if self._start is None and self._builder.stops:
            self._start = pose

    def frame(self, t: float, seen: list[dict]) -> None:
        if self._builder is not None and len(self._builder.stops) < MAX_STOPS:
            self._builder.frame(t, seen)

    async def update(self, run) -> bool:
        """Solve again if there is something new. `run(fn, *args)` runs it
        in another thread. True if the message changed."""
        builder, start = self._builder, self._start
        if builder is None or start is None or builder.version == self._solved:
            return False
        version, measured = builder.version, builder.log()
        try:
            message = await run(solve, measured, start)
        except (RuntimeError, np.linalg.LinAlgError) as e:
            log.warning("graph not solved: %s", e)
            message = self.message | {"status": f"not solved: {e}"}
        if self._builder is not builder:  # cleared meanwhile
            return False
        if len(builder.stops) >= MAX_STOPS:
            message["status"] = f"full at {MAX_STOPS} stops"
        self._solved, self.message = version, message
        return True


def solve(measured: Log, start: Pose) -> dict:
    return graph_message(measured, solve_nonlinear(measured), start)


def graph_message(measured: Log, s: Solution, start: Pose) -> dict:
    turn = math.radians(start.heading)

    def place(point) -> dict:
        x, y = rotation(turn) @ point + [start.x, start.y]
        return {"x": round(float(x), 4), "y": round(float(y), 4)}

    return {
        "type": "graph",
        "stops": [
            place(pose[:2]) | {"ellipse": ellipse(cov, turn)} for pose, cov in zip(s.poses, s.pose_cov)
        ],
        "markers": [
            place(m) | {"id": k, "ellipse": ellipse(s.marker_cov[k], turn)} for k, m in s.markers.items()
        ],
        "sightings": [[v.stop, v.marker] for v in measured.sightings],
        # About 1 when the sigmas agree with the data; nothing to check at 0 dof.
        "reduced_cost": round(s.reduced_cost, 2) if s.dof else None,
        "dof": s.dof,
        "status": "",
    }
