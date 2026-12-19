"""Graph SLAM in 2D: robot stops + ArUco markers, by weighted least squares.

Offline, to learn and experiment: the robot does not use it (yet).

Two versions of the same problem:
- solve_linear: the gyro headings are trusted, the unknowns are positions
  only, and the problem is exactly A w = b;
- solve_nonlinear: the headings are unknown too (Gauss-Newton).

Every row is divided by its sigma, so all residuals are in "number of sigmas".

Frames: as in mapping.py (x forward at heading 0, y left, CCW), but angles
are in RADIANS here. A stop is a pose: turn to its heading, look, then drive
to the next one. Turning in place is a new stop, with a move of 0.
"""

import math
from dataclasses import dataclass, field, replace

import numpy as np


@dataclass
class Sighting:
    stop: int  # i: where the robot was
    marker: int  # k: the marker's ArUco id
    ahead: float  # m, from the robot's centre, in the robot's frame
    left: float


@dataclass
class Known:
    """A marker already on the map (from an earlier graph): a prior."""

    x: float
    y: float
    sigma: float  # m


@dataclass
class Fix:
    """A stop placed on the map by other means (a scan matched to it)."""

    stop: int
    x: float
    y: float
    heading: float  # rad


@dataclass
class Log:
    """What the robot measured."""

    headings: list[float]  # rad, gyro, one per stop
    # m, from stop i to i+1: [ahead, left] in the frame of stop i (one fewer
    # than the stops). A straight drive is [distance, 0].
    moves: list[tuple[float, float]]
    sightings: list[Sighting] = field(default_factory=list)
    start: tuple[float, float] = (0.0, 0.0)  # where the first stop is, if known
    known: dict[int, Known] = field(default_factory=dict)
    fixes: list[Fix] = field(default_factory=list)


@dataclass
class Noise:
    """Standard deviations: first guesses, to be measured on the robot."""

    start: float = 0.001  # m: we choose the origin...
    start_turn: float = 0.001  # rad: ... and the direction
    fix: float = 0.05  # m, a scan matched to the map
    fix_turn: float = math.radians(3.0)
    move_floor: float = 0.01  # m
    move_ratio: float = 0.06  # per metre driven
    turn: float = math.radians(1.0)  # gyro error between two stops
    sight_floor: float = 0.01  # m
    sight_ratio: float = 0.02  # per metre to the marker

    def move(self, move: tuple[float, float]) -> float:
        return self.move_floor + self.move_ratio * math.hypot(*move)

    def sight(self, s: Sighting) -> float:
        return self.sight_floor + self.sight_ratio * math.hypot(s.ahead, s.left)


@dataclass
class Solution:
    poses: np.ndarray  # (stops, 3): x, y, heading
    markers: dict[int, np.ndarray]  # id -> (x, y)
    pose_cov: np.ndarray  # (stops, 2, 2): uncertainty of x, y
    marker_cov: dict[int, np.ndarray]  # id -> (2, 2)
    cost: float  # E at the minimum
    dof: int  # rows - unknowns: the redundancy
    iterations: int = 1

    @property
    def reduced_cost(self) -> float:
        """About 1 when the sigmas agree with the data."""
        return self.cost / self.dof if self.dof else math.nan


def rotation(a: float) -> np.ndarray:
    """Robot frame -> map frame."""
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def marker_ids(log: Log) -> list[int]:
    return sorted({s.marker for s in log.sightings} | set(log.known))


def dead_reckoning(log: Log) -> np.ndarray:
    """Poses (stops, 3) from the moves alone."""
    poses = np.zeros((len(log.headings), 3))
    poses[:, 2] = log.headings
    poses[0, :2] = log.start
    for i, move in enumerate(log.moves):
        poses[i + 1, :2] = poses[i, :2] + rotation(log.headings[i]) @ move
    return poses


# -- version 1: headings known ------------------------------------------------


def build_linear(log: Log, noise: Noise) -> tuple[np.ndarray, np.ndarray]:
    """A and b, for w = [x0, y0, x1, y1, ..., then mx, my of each marker]."""
    n, ids = len(log.headings), marker_ids(log)
    pairs = 1 + len(log.moves) + len(log.sightings) + len(log.known) + len(log.fixes)
    A = np.zeros((2 * pairs, 2 * (n + len(ids))))
    b = np.zeros(len(A))
    I = np.eye(2)

    def at(point: int) -> slice:
        """Columns (or rows) of the x, y pair number `point`."""
        return slice(2 * point, 2 * point + 2)

    # Start: p_0 = start
    A[at(0), at(0)] = I / noise.start
    b[at(0)] = np.array(log.start) / noise.start
    row = 1

    # Moves: p_(i+1) - p_i = R(heading_i) [ahead, left]
    for i, move in enumerate(log.moves):
        sigma = noise.move(move)
        A[at(row), at(i + 1)] = I / sigma
        A[at(row), at(i)] = -I / sigma
        b[at(row)] = rotation(log.headings[i]) @ move / sigma
        row += 1

    # Sightings: m_k - p_i = R(heading_i) [ahead, left]
    for s in log.sightings:
        sigma = noise.sight(s)
        A[at(row), at(n + ids.index(s.marker))] = I / sigma
        A[at(row), at(s.stop)] = -I / sigma
        b[at(row)] = rotation(log.headings[s.stop]) @ [s.ahead, s.left] / sigma
        row += 1

    # Known places: one point each, like the start
    places = [(n + ids.index(k), m.x, m.y, m.sigma) for k, m in log.known.items()]
    places += [(f.stop, f.x, f.y, noise.fix) for f in log.fixes]
    for point, x, y, sigma in places:
        A[at(row), at(point)] = I / sigma
        b[at(row)] = np.array([x, y]) / sigma
        row += 1
    return A, b


def solve_linear(log: Log, noise: Noise | None = None) -> Solution:
    A, b = build_linear(log, noise or Noise())
    w = np.linalg.lstsq(A, b, rcond=None)[0]
    cov = np.linalg.inv(A.T @ A)
    n = len(log.headings)
    points = w.reshape(-1, 2)
    blocks = [cov[2 * j : 2 * j + 2, 2 * j : 2 * j + 2] for j in range(len(points))]
    return Solution(
        poses=np.column_stack([points[:n], log.headings]),
        markers=dict(zip(marker_ids(log), points[n:])),
        pose_cov=np.array(blocks[:n]),
        marker_cov=dict(zip(marker_ids(log), blocks[n:])),
        cost=float(np.sum((A @ w - b) ** 2)),
        dof=A.shape[0] - A.shape[1],
    )


# -- version 2: headings unknown ----------------------------------------------


def residuals(w: np.ndarray, log: Log, noise: Noise) -> tuple[np.ndarray, np.ndarray]:
    """r(w) and its Jacobian J, for w = [x0, y0, h0, x1, ..., then mx, my of
    each marker]. Written in the robot's frame: predicted - measured."""
    n, ids = len(log.headings), marker_ids(log)
    r = np.zeros(3 + 3 * len(log.moves) + 2 * len(log.sightings) + 2 * len(log.known) + 3 * len(log.fixes))
    J = np.zeros((len(r), len(w)))

    def relative(row: int, i: int, target: int, measured, sigma: float) -> None:
        """Two rows: the point at w[target:target+2] seen from stop i."""
        p, h = 3 * i, w[3 * i + 2]
        to_robot = rotation(h).T
        delta = w[target : target + 2] - w[p : p + 2]
        c, s = math.cos(h), math.sin(h)
        r[row : row + 2] = (to_robot @ delta - measured) / sigma
        J[row : row + 2, target : target + 2] = to_robot / sigma
        J[row : row + 2, p : p + 2] = -to_robot / sigma
        J[row : row + 2, p + 2] = np.array([[-s, c], [-c, -s]]) @ delta / sigma

    def place(row: int, first: int, value, sigma) -> None:
        """One row per value: w[first], w[first + 1]... are known."""
        rows, columns = slice(row, row + len(value)), slice(first, first + len(value))
        r[rows] = (w[columns] - value) / sigma
        J[rows, columns] = np.diag(1 / np.array(sigma))

    # Start: the first pose, at the gyro's first heading
    place(0, 0, [*log.start, log.headings[0]], [noise.start, noise.start, noise.start_turn])
    row = 3

    for i, move in enumerate(log.moves):
        relative(row, i, 3 * (i + 1), move, noise.move(move))
        turn = log.headings[i + 1] - log.headings[i]
        r[row + 2] = (w[3 * i + 5] - w[3 * i + 2] - turn) / noise.turn
        J[row + 2, 3 * i + 5] = 1 / noise.turn
        J[row + 2, 3 * i + 2] = -1 / noise.turn
        row += 3

    for s in log.sightings:
        relative(row, s.stop, 3 * n + 2 * ids.index(s.marker), [s.ahead, s.left], noise.sight(s))
        row += 2

    for k, m in log.known.items():
        place(row, 3 * n + 2 * ids.index(k), [m.x, m.y], [m.sigma, m.sigma])
        row += 2

    for f in log.fixes:
        place(row, 3 * f.stop, [f.x, f.y, f.heading], [noise.fix, noise.fix, noise.fix_turn])
        row += 3
    return r, J


def first_guess(log: Log) -> np.ndarray:
    """Dead reckoning, each marker where it is known to be, or placed from
    its first sighting."""
    poses = dead_reckoning(log)
    markers = {k: [m.x, m.y] for k, m in log.known.items()}
    for s in log.sightings:
        if s.marker not in markers:
            x, y, h = poses[s.stop]
            markers[s.marker] = [x, y] + rotation(h) @ [s.ahead, s.left]
    return np.concatenate([poses.ravel(), *(markers[k] for k in marker_ids(log))])


def solve_nonlinear(
    log: Log, noise: Noise | None = None, max_iterations: int = 20, tolerance: float = 1e-8
) -> Solution:
    noise = noise or Noise()
    w = first_guess(log)
    for iteration in range(1, max_iterations + 1):
        r, J = residuals(w, log, noise)
        # Same answer as lstsq(J, -r), but much faster on a long path.
        step = np.linalg.solve(J.T @ J, -J.T @ r)
        w = w + step
        if np.abs(step).max() < tolerance:
            break
    else:
        raise RuntimeError(f"no convergence after {max_iterations} iterations")

    r, J = residuals(w, log, noise)
    cov = np.linalg.inv(J.T @ J)
    n, ids = len(log.headings), marker_ids(log)

    def block(j: int) -> np.ndarray:
        return cov[j : j + 2, j : j + 2]

    return Solution(
        poses=w[: 3 * n].reshape(n, 3),
        markers={k: w[3 * n + 2 * j : 3 * n + 2 * j + 2] for j, k in enumerate(ids)},
        pose_cov=np.array([block(3 * i) for i in range(n)]),
        marker_cov={k: block(3 * n + 2 * j) for j, k in enumerate(ids)},
        cost=float(r @ r),
        dof=J.shape[0] - J.shape[1],
        iterations=iteration,
    )


# -- simulator ----------------------------------------------------------------


@dataclass
class Truth:
    poses: np.ndarray  # (stops, 3)
    markers: dict[int, np.ndarray]


ROOM = {24: (2.6, 0.3), 32: (2.5, 2.4), 5: (1.0, 2.7), 9: (-0.6, 2.2), 45: (-0.7, 0.4), 46: (1.6, -0.6)}


def simulate(
    rng: np.random.Generator,
    noise: Noise | None = None,
    laps: int = 1,
    overlap: int = 1,
    markers: dict[int, tuple[float, float]] | None = None,
    fov: float = math.radians(62),
    max_range: float = 2.5,
) -> tuple[Truth, Log]:
    """Laps of a 2 m square, 0.5 m at a time, with 45 degree turns at the
    corners. The measurements are the truth plus Gaussian errors.

    `overlap`: steps of the first side driven again at the end, to see the
    first markers (24 and 46) again."""
    noise = noise or Noise()
    world = {k: np.array(m, float) for k, m in (markers or ROOM).items()}
    # (distance, turn on arrival) of each step
    side = [(0.5, 0)] * 4 + [(0.0, math.pi / 4)] * 2
    steps = side * 4 * laps + [(0.5, 0)] * overlap

    poses = [np.zeros(3)]
    headings, moves = [0.0], []
    for d, turn in steps:
        x, y, h = poses[-1]
        poses.append(np.array([x + d * math.cos(h), y + d * math.sin(h), h + turn]))
        headings.append(headings[-1] + turn + rng.normal(0, noise.turn))
        moves.append((d, 0.0))
    # The log contains the planned moves; the real ones slip a little, ahead
    # and sideways.
    for i, (d, turn) in enumerate(steps):
        slip = rng.normal(0, noise.move((d, 0.0)), 2)
        h = poses[i][2]
        poses[i + 1][:2] = poses[i][:2] + rotation(h) @ ([d, 0] + slip)

    sightings = []
    for i, (x, y, h) in enumerate(poses):
        for k, m in world.items():
            ahead, left = rotation(h).T @ (m - [x, y])
            if abs(math.atan2(left, ahead)) < fov / 2 and math.hypot(ahead, left) < max_range:
                sigma = noise.sight(Sighting(i, k, ahead, left))
                ahead, left = np.array([ahead, left]) + rng.normal(0, sigma, 2)
                sightings.append(Sighting(i, k, float(ahead), float(left)))
    return Truth(np.array(poses), world), Log(headings, moves, sightings)


def without_loop_closure(log: Log, first: int = 6, last: int = 20) -> Log:
    """The same log, as if the markers seen from the first stops were not
    recognised when the robot comes back (from stop `last` on)."""
    early = {s.marker for s in log.sightings if s.stop < first}
    kept = [s for s in log.sightings if s.stop < last or s.marker not in early]
    return replace(log, sightings=kept)
