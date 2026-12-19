"""From a drive to the measurements of slam.py: recorded (recorder.py, JSONL)
or live (slam_live.py).

The drive is cut into stops (wheels off for a moment) and the moves
between them:
- heading of a stop: the gyro's, averaged over the stop;
- move: dead reckoning with the robot's own speed model, curves included;
- sightings: the median of each marker's sightings during the stop. They
  share the same errors, so they count as one measurement, not twenty.
"""

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from statistics import median

from pyrobot.config import Config
from pyrobot.mapping import Mapper, Pose
from pyrobot.slam import Fix, Known, Log, Sighting, rotation

MIN_STOP_S = 0.6  # shorter pauses are part of the move
SETTLE_S = 0.3  # after the wheels stop: still rolling, blurred image
# Same limits as the live map (server.py): farther is too imprecise.
MAX_DISTANCE_M, MIN_SIDE_PX = 2.5, 25
MAX_SIGHTINGS = 20  # per marker and stop: more brings nothing new
MAX_JUMP_DEG = 20.0  # between two rows (20 ms): the heading was reset


def read_log(path: str | Path, cfg: Config | None = None) -> Log:
    with open(path) as f:
        return log_from_rows([json.loads(line) for line in f if line.strip()], cfg)


@dataclass
class Stop:
    first: float  # s, wheels off since
    last: float  # s, latest row with the wheels off
    x: float  # m, dead reckoning, in the gyro's frame
    y: float
    heading_sum: float = 0.0  # deg, once settled
    heading_n: int = 0
    seen: dict[int, list[tuple[float, float]]] = field(default_factory=dict)  # id -> (ahead, left)
    fix: tuple[float, float, float] | None = None  # x, y, map heading - gyro heading (deg)

    @property
    def heading(self) -> float:
        return math.radians(self.heading_sum / self.heading_n)


class LogBuilder:
    """Builds the Log row by row: from a recording, or live on the robot."""

    def __init__(self, cfg: Config | None = None):
        self.cfg = cfg or Config()
        self.stops: list[Stop] = []
        self.version = 0  # changes when there is something new to solve
        self._current: Stop | None = None  # maybe too short to count, so far
        self._mapper = Mapper(self.cfg)  # for its dead reckoning only
        self._previous: tuple | None = None
        self._fix: tuple[float, float, float] | None = None  # for the stop about to begin

    @property
    def odometer(self) -> tuple[float, float]:
        """Dead reckoning, in the same frame as the stops."""
        return self._mapper.x, self._mapper.y

    def row(self, t: float, left: float, right: float, heading: float) -> None:
        """The wheel powers and the gyro heading (deg) at time t."""
        if self._previous is not None:  # these powers held until now
            t0, left0, right0, heading0 = self._previous
            self._mapper.odometry(left0, right0, heading0, t - t0)
        self._previous = (t, left, right, heading)
        if left or right:
            self._current = self._fix = None
            return
        if self._current is None:
            self._current = Stop(t, t, *self.odometer)
        if self._fix is not None:
            self._current.fix, self._fix = self._fix, None
            self.version += 1
        stop = self._current
        stop.last = t
        if t >= stop.first + SETTLE_S:
            stop.heading_sum += heading
            stop.heading_n += 1
        is_new = not self.stops or self.stops[-1] is not stop
        if is_new and t - stop.first >= MIN_STOP_S and stop.heading_n:
            self.stops.append(stop)
            self.version += 1

    def fix(self, x: float, y: float, heading_offset: float) -> None:
        """A scan just told where the robot is; it has not moved since."""
        self._fix = (x, y, heading_offset)

    def frame(self, t: float, seen: list[dict]) -> None:
        """Markers in the image taken at time t. It is known a bit later, so
        the robot may have left since, or stopped."""
        stop = self._current
        if stop is None and self.stops and t <= self.stops[-1].last:
            stop = self.stops[-1]
        if stop is None or t < stop.first + SETTLE_S:
            return
        for m in seen:
            near = math.hypot(m["forward"], m["right"]) < MAX_DISTANCE_M
            sightings = stop.seen.setdefault(m["id"], []) if near and m["side_px"] > MIN_SIDE_PX else None
            if sightings is not None and len(sightings) < MAX_SIGHTINGS:
                sightings.append((m["forward"] + self.cfg.camera_offset_m, -m["right"]))
                self.version += 1

    def log(self, start: Pose | None = None, known: dict[int, Known] | None = None) -> Log:
        """The measurements so far. `start`: the first stop on the map; by
        default the origin, at heading 0."""
        start = start or Pose()
        if not self.stops:
            raise ValueError(f"no stop of at least {MIN_STOP_S} s in the recording")
        moves = []
        for a, b in zip(self.stops, self.stops[1:]):
            ahead, left = rotation(a.heading).T @ [b.x - a.x, b.y - a.y]
            moves.append((float(ahead), float(left)))
        sightings = [
            Sighting(i, k, median(a for a, _ in seen), median(l for _, l in seen))
            for i, stop in enumerate(self.stops)
            for k, seen in sorted(stop.seen.items())
        ]
        turn = math.radians(start.heading) - self.stops[0].heading  # gyro -> map
        fixes = [
            Fix(i, s.fix[0], s.fix[1], s.heading + math.radians(s.fix[2]))
            for i, s in enumerate(self.stops) if s.fix
        ]
        return Log([s.heading + turn for s in self.stops], moves, sightings,
                   (start.x, start.y), known or {}, fixes)


def log_from_rows(rows: list[dict], cfg: Config | None = None) -> Log:
    builder, previous = LogBuilder(cfg), None
    for row in rows:
        if "heading" not in row:
            raise ValueError(f"no gyro heading at t = {row['t']}: was the IMU ready?")
        if row.get("handled"):
            raise ValueError(f"the robot was lifted at t = {row['t']}: the path is cut")
        if previous is not None and abs(row["heading"] - previous) > MAX_JUMP_DEG:
            raise ValueError(f"the heading was reset at t = {row['t']}")
        previous = row["heading"]
        builder.row(row["t"], row["left"], row["right"], row["heading"])
        if "markers" in row:
            builder.frame(row["markers"]["t"], row["markers"]["seen"])
    return builder.log()
