"""Top-down map of the room from ToF scans.

The map is an occupancy grid: each cell holds evidence (log-odds) that it
is occupied, > 0 obstacle, < 0 free, 0 unknown. A scan is a set of ToF
readings taken at stops while turning in place; each of the 8 columns of a
reading becomes a ray: free cells along it, an obstacle at its end.

The robot's position comes from dead reckoning: the gyro heading, and the
speed from the wheel powers (the model measured for straight drives,
±6 %), whatever drives the wheels. Before adding a scan, it is matched
against the map built so far (search for the small shift that lines the
new hits up with the known obstacles), which corrects that drift.

Between scans, single ToF frames are added too, with less weight: once
per stop when standing still, and a few times a second while driving
(the position is then only estimated).

Frames: x forward at the map's heading 0, y to the left, heading CCW (deg).
"""

import base64
import json
import logging
import math
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from pyrobot.config import Config

log = logging.getLogger(__name__)


def wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


HIT = 0.9  # evidence added at a ray's end
MISS = -0.4  # ... and along it (weaker: a thin ray may graze an obstacle)
LIMIT = 4.0  # cap, so the map can still change when things move


@dataclass
class Pose:
    x: float = 0.0  # m
    y: float = 0.0
    heading: float = 0.0  # deg, CCW

    def as_dict(self) -> dict:
        return {"x": round(self.x, 3), "y": round(self.y, 3), "heading": round(self.heading, 2)}


@dataclass
class Ray:
    bearing: float  # deg, relative to the robot heading, CCW (left) positive
    range: float  # m, horizontal, from the sensor
    hit: bool = True  # False: no obstacle, only free space up to `range`


@dataclass
class Reading:
    rays: list[Ray]
    # Covered stretches, something above the robot (under a bed, a table):
    # (bearing, from, to), horizontal metres from the sensor.
    overhead: list[tuple[float, float, float]]


def zone_angles(cfg: Config, row: int, col: int) -> tuple[float, float]:
    """(bearing, elevation) of a zone's centre, degrees. Row 0 is the top
    of the image, column 0 its left (positive, CCW bearing)."""
    width = cfg.tof_hfov_deg / 8
    return (3.5 - col) * width + cfg.tof_yaw_deg, (3.5 - row) * width + cfg.tof_pitch_deg


def analyse_reading(distance, valid, cfg: Config) -> Reading:
    """Sort each zone's hit by its height above the floor:

    - floor (within floor_tolerance_m): free space up to it;
    - obstacle (above the floor, up to the robot's height plus a margin),
      or below the floor level: the beam glanced off a shiny floor and hit
      something farther, which is low;
    - overhead (above the robot): it can drive under; drawn separately.

    Free space only counts where the beam stays within the robot's height
    band, so a beam rising under a bed does not clear the floor beyond.
    Each column gives one ray: its nearest obstacle, or else its longest
    free stretch.
    """
    top = cfg.robot_clearance_m + 0.02
    rays, overhead = [], []
    for col in range(8):
        nearest = None  # horizontal distance of the nearest obstacle
        free = 0.0
        high = []
        bearing = 0.0
        for row in range(8):
            i = row * 8 + col
            if not valid[i]:
                continue
            bearing, elev = zone_angles(cfg, row, col)
            e = math.radians(elev)
            d = min(distance[i] / 1000, cfg.map_max_range_m / max(0.2, math.cos(e)))
            far = distance[i] / 1000 > cfg.map_max_range_m
            horizontal = d * math.cos(e)
            z = cfg.tof_height_m + d * math.sin(e)
            if far:
                kind = "free"
            elif abs(z) <= cfg.floor_tolerance_m:
                kind = "free"  # the floor
            elif z > top:
                kind = "overhead"
            else:
                kind = "obstacle"
            if kind == "obstacle":
                if nearest is None or horizontal < nearest:
                    nearest = horizontal
                continue
            if kind == "overhead":
                high.append(horizontal)
            # Free up to where the beam leaves the robot's height band:
            # rising above it, or reaching the floor.
            if e > 1e-6:
                horizontal = min(horizontal, (top - cfg.tof_height_m) / math.tan(e))
            elif e < -1e-6:
                horizontal = min(horizontal, cfg.tof_height_m / math.tan(-e))
            free = max(free, horizontal)
        bearing = zone_angles(cfg, 0, col)[0]
        if nearest is not None:
            rays.append(Ray(bearing, nearest))
        elif free > 0.05:
            rays.append(Ray(bearing, min(free, cfg.map_max_range_m), hit=False))
        # Covered only where the robot's height band is seen open beneath:
        # free space reaching that far, or an obstacle farther back (the
        # wall under a bed). Otherwise it may just be the top of a wall
        # whose lower rows got no echo (glancing off a shiny floor).
        def open_beneath(h: float) -> bool:
            if nearest is not None:
                return nearest > h + 0.10
            return free >= 0.8 * h

        high = [h for h in high if open_beneath(h)]
        if high:
            # The underside is a surface: covered from its first hit to the
            # obstacle under it (or its last hit).
            end = nearest if nearest is not None else max(high)
            overhead.append((bearing, min(high), max(end, min(high) + 0.05)))
    return Reading(rays, overhead)


def reading_rays(distance, valid, cfg: Config) -> list[Ray]:
    """The 8 rays of one ToF frame (see analyse_reading)."""
    return analyse_reading(distance, valid, cfg).rays


def median_frame(frames: list[dict]) -> tuple[list[int], list[bool]]:
    """Combine a few frames taken at the same place (less jitter)."""
    distance, valid = [], []
    for i in range(64):
        values = [f["distance"][i] for f in frames if f["valid"][i]]
        # Valid in most frames, or it is a flickering edge.
        ok = len(values) * 2 > len(frames)
        valid.append(ok)
        distance.append(int(np.median(values)) if ok else 0)
    return distance, valid


class OccupancyGrid:
    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.cell = cfg.map_cell_m
        self.size = cfg.map_size_cells
        self.logodds = np.zeros((self.size, self.size), np.float32)
        # Evidence of something above the robot (it can drive under).
        self.overhead = np.zeros((self.size, self.size), np.float32)

    def to_cells(self, xy: np.ndarray) -> np.ndarray:
        """World points (N, 2) -> integer (col, row), origin in the middle."""
        return np.floor(xy / self.cell).astype(np.int64) + self.size // 2

    def _inside(self, cells: np.ndarray) -> np.ndarray:
        return np.all((cells >= 0) & (cells < self.size), axis=1)

    @property
    def occupied_cells(self) -> int:
        return int(np.count_nonzero(self.logodds > 0.5))

    def add_overhead(self, pose: Pose, stretches: list[tuple[float, float, float]], weight=1.0) -> None:
        if not stretches:
            return
        sensor = self.sensor_position(pose)
        width = self.cfg.tof_hfov_deg / 8
        pts = []
        for bearing, start, end in stretches:
            steps = np.arange(start, end, self.cell / 2)
            for k in range(7):  # fill the column's wedge
                a = math.radians(pose.heading + bearing + width * (k / 6 - 0.5))
                pts.append(sensor + steps[:, None] * np.array([math.cos(a), math.sin(a)]))
        cells = self._unique(np.concatenate(pts))
        if len(cells):
            self.overhead[cells[:, 1], cells[:, 0]] = np.minimum(
                LIMIT, self.overhead[cells[:, 1], cells[:, 0]] + weight
            )

    def integrate(self, pose: Pose, rays: list[Ray], weight: float = 1.0) -> None:
        sensor = self.sensor_position(pose)
        # A column is ~5.6 deg wide: 7 sub-rays fill the wedge.
        width = self.cfg.tof_hfov_deg / 8
        offsets = [width * (k / 6 - 0.5) for k in range(7)]
        free, hits = [], []
        for ray in rays:
            for db in offsets:
                a = math.radians(pose.heading + ray.bearing + db)
                direction = np.array([math.cos(a), math.sin(a)])
                steps = np.arange(0.0, ray.range - self.cell, self.cell / 2)
                free.append(sensor + steps[:, None] * direction)
                if ray.hit:
                    hits.append(sensor + ray.range * direction)
        if not free:
            return
        free_cells = self._unique(np.concatenate(free) if free else np.empty((0, 2)))
        hit_cells = self._unique(np.array(hits).reshape(-1, 2))
        # A cell both crossed and hit counts as hit.
        hit_set = {tuple(c) for c in hit_cells}
        free_cells = np.array([c for c in free_cells if tuple(c) not in hit_set]).reshape(-1, 2)
        for cells, delta in ((free_cells, MISS), (hit_cells, HIT)):
            if len(cells):
                self.logodds[cells[:, 1], cells[:, 0]] += delta * weight
        np.clip(self.logodds, -LIMIT, LIMIT, out=self.logodds)

    def _unique(self, xy: np.ndarray) -> np.ndarray:
        cells = self.to_cells(xy)
        cells = cells[self._inside(cells)]
        return np.unique(cells, axis=0) if len(cells) else cells

    def sensor_position(self, pose: Pose) -> np.ndarray:
        a = math.radians(pose.heading)
        return np.array([pose.x, pose.y]) + self.cfg.tof_offset_m * np.array([math.cos(a), math.sin(a)])

    def hit_points(self, pose: Pose, rays: list[tuple[float, Ray]]) -> np.ndarray:
        """World points of the rays' ends; `rays` pairs a heading offset
        (from `pose.heading`) with each ray."""
        points = []
        for dh, ray in rays:
            p = Pose(pose.x, pose.y, pose.heading + dh)
            a = math.radians(p.heading + ray.bearing)
            points.append(self.sensor_position(p) + ray.range * np.array([math.cos(a), math.sin(a)]))
        return np.array(points).reshape(-1, 2)

    def match_evidence(self) -> np.ndarray:
        """Obstacle evidence, spread to the neighbouring cells at half
        strength: a hit one cell off a known wall still counts."""
        e = np.clip(self.logodds, 0, None)
        spread = e.copy()
        for axis in (0, 1):
            for shift in (-1, 1):
                spread = np.maximum(spread, np.roll(e, shift, axis=axis) * 0.5)
        return spread

    def match(
        self, pose: Pose, rays: list[tuple[float, Ray]], max_shift_m=0.12, max_turn_deg=4.0
    ) -> tuple[Pose, dict]:
        """Brute-force search for the pose near `pose` where the scan's hits
        land best on known obstacles. Returns the best pose and the stats."""
        evidence = self.match_evidence()
        best = (-1.0, 0.0, 0.0, 0.0)  # score, dx, dy, dturn
        shifts = np.arange(-max_shift_m, max_shift_m + 1e-9, self.cell)
        dx, dy = (g.ravel() for g in np.meshgrid(shifts, shifts))
        # Prefer the smallest correction when scores tie (flat walls).
        penalty = 0.02 * np.hypot(dx, dy) / self.cell
        for dturn in np.arange(-max_turn_deg, max_turn_deg + 1e-9, 1.0):
            base = self.hit_points(Pose(pose.x, pose.y, pose.heading + dturn), rays)
            if not len(base):
                return pose, {"matched": False, "reason": "no hits"}
            pts = base[None, :, :] + np.stack([dx, dy], axis=1)[:, None, :]
            cells = self.to_cells(pts.reshape(-1, 2)).reshape(len(dx), -1, 2)
            np.clip(cells, 0, self.size - 1, out=cells)
            score = evidence[cells[..., 1], cells[..., 0]].sum(axis=1) - penalty - 0.05 * abs(dturn)
            k = int(np.argmax(score))
            if score[k] > best[0]:
                best = (float(score[k]), float(dx[k]), float(dy[k]), float(dturn))
        score, bx, by, bt = best
        # Score of the uncorrected pose, to report how much matching helped.
        base = self.hit_points(pose, rays)
        cells = np.clip(self.to_cells(base), 0, self.size - 1)
        before = float(evidence[cells[:, 1], cells[:, 0]].sum())
        stats = {
            "matched": True,
            "shift_m": [round(bx, 3), round(by, 3)],
            "turn_deg": round(bt, 1),
            "score_before": round(before, 1),
            "score_after": round(score, 1),
            "hits": len(base),
        }
        return Pose(pose.x + bx, pose.y + by, pose.heading + bt), stats

    def encode(self) -> str:
        """Cells as bytes (0 = sure free, 128 = unknown, 255 = sure
        occupied), row 0 = smallest y, base64."""
        img = np.round(128 + self.logodds * (127 / LIMIT)).astype(np.uint8)
        return base64.b64encode(img.tobytes()).decode()

    def encode_overhead(self) -> str:
        """Covered cells as bits (numpy packbits, same order), base64."""
        return base64.b64encode(np.packbits(self.overhead >= 0.5).tobytes()).decode()


class Mapper:
    """The map and the robot's position on it."""

    MIN_OCCUPIED_TO_MATCH = 15  # an almost empty map gives no reference
    MIN_FIT = 0.4  # mean evidence per hit for a match to count (HIT = 0.9)

    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.reset()

    def reset(self) -> None:
        self.grid = OccupancyGrid(self.cfg)
        self.x = self.y = 0.0
        # Map heading = IMU heading + offset (the IMU heading can be zeroed,
        # and scan matching corrects it).
        self.heading_offset = 0.0
        self.scans = 0
        self.last_match: dict | None = None
        self.landmarks: dict[int, "Landmark"] = {}
        # False after loading a saved map or being carried, until a marker or
        # a clear scan match says where the robot is; meanwhile nothing is added.
        self.localized = True
        # Driven since a scan or a marker last confirmed the position.
        self.unconfirmed_m = 0.0
        self.dirty = False  # grid changed since the last map message

    def pose(self, imu_heading: float) -> Pose:
        return Pose(self.x, self.y, imu_heading + self.heading_offset)

    def carried(self) -> None:
        """The robot was lifted: it may be put down anywhere."""
        if self.grid.occupied_cells >= self.MIN_OCCUPIED_TO_MATCH or any(
            m.anchored for m in self.landmarks.values()
        ):
            self.localized = False
        else:  # too little on the map to find itself again: start over
            self.reset()
            self.dirty = True

    def heading_zeroed(self, old_imu_heading: float) -> None:
        """The IMU heading was reset to 0: keep the map consistent."""
        self.heading_offset += old_imu_heading

    def odometry(self, left: float, right: float, imu_heading: float, dt: float) -> None:
        """Dead reckoning from the wheel powers over `dt` seconds."""
        from pyrobot.control import DriveGains

        g = DriveGains()

        def wheel(p: float) -> float:  # m/s, with the dead zone
            excess = abs(p) - g.dead_zone
            return math.copysign(excess * g.m_per_s_per_power, p) if excess > 0 else 0.0

        speed = (wheel(left) + wheel(right)) / 2  # spinning in place: 0
        if speed:
            self.moved(speed * dt, imu_heading)

    def add_frame(self, distance, valid, imu_heading: float, weight: float) -> None:
        """One ToF frame from the current pose (no matching)."""
        if not self.localized:
            return
        reading = analyse_reading(distance, valid, self.cfg)
        if reading.rays or reading.overhead:
            self.grid.integrate(self.pose(imu_heading), reading.rays, weight)
            self.grid.add_overhead(self.pose(imu_heading), reading.overhead, weight)
            self.dirty = True

    def moved(self, distance: float, imu_heading: float) -> None:
        """Dead reckoning after a straight drive at `imu_heading`."""
        a = math.radians(imu_heading + self.heading_offset)
        self.x += distance * math.cos(a)
        self.y += distance * math.sin(a)
        self.unconfirmed_m += abs(distance)

    def add_scan(self, readings: list[tuple[float, list, list]], match=True) -> dict:
        """`readings`: (imu heading, distance[64], valid[64]) per stop."""
        if not readings:
            return {"matched": False, "reason": "no readings"}
        ref = readings[0][0]
        rays = [
            (h - ref, ray)
            for h, distance, valid in readings
            for ray in reading_rays(distance, valid, self.cfg)
            if ray.hit  # matching uses the obstacles only
        ]
        pose = self.pose(ref)
        stats = {"matched": False, "reason": "first scan"}
        if not self.localized:
            # Saved map, position only guessed: search wider, and add
            # nothing unless the scan clearly fits.
            if self.grid.occupied_cells >= self.MIN_OCCUPIED_TO_MATCH and rays:
                corrected, stats = self.grid.match(pose, rays, max_shift_m=0.3, max_turn_deg=10.0)
                if stats["score_after"] >= self.MIN_FIT * stats["hits"]:
                    self.x, self.y = corrected.x, corrected.y
                    self.heading_offset += corrected.heading - pose.heading
                    self.localized = True
                    self.unconfirmed_m = 0.0
                    stats["reason"] = "located on the saved map"
            if not self.localized:
                self.last_match = {"matched": False, "reason": "not located: no clear fit, look for a marker"}
                return self.last_match
        elif match and self.grid.occupied_cells >= self.MIN_OCCUPIED_TO_MATCH and rays:
            corrected, stats = self.grid.match(pose, rays)
            # Only trust a clear fit: enough of the hits on known obstacles.
            # Otherwise (new area, something moved) keep dead reckoning.
            good = stats["score_after"] >= self.MIN_FIT * stats["hits"]
            if good:
                self.x, self.y = corrected.x, corrected.y
                self.heading_offset += corrected.heading - pose.heading
                self.unconfirmed_m = 0.0
            else:
                stats = stats | {"matched": False, "reason": "weak match, kept dead reckoning"}
        for h, distance, valid in readings:
            reading = analyse_reading(distance, valid, self.cfg)
            self.grid.integrate(self.pose(h), reading.rays)
            self.grid.add_overhead(self.pose(h), reading.overhead)
        self.scans += 1
        self.last_match = stats
        self.dirty = True
        return stats

    # Landmarks: sightings before a marker becomes an anchor, and the
    # disagreement beyond which a sighting is ignored.
    FREEZE_SIGHTINGS = 5
    OUTLIER_M, OUTLIER_DEG = 0.30, 15.0
    MOVED_AFTER = 20  # consecutive outliers: the marker moved, or we are lost
    # Dead reckoning (±6 %, more with slip) can not be OUTLIER_M off before
    # this distance: the marker was moved. Beyond it, doubt the robot instead.
    TRUSTED_M = 1.5

    def _marker_in_map(self, pose: Pose, forward: float, right: float, facing: float):
        a = math.radians(pose.heading)
        ahead, left = forward + self.cfg.camera_offset_m, -right
        x = pose.x + ahead * math.cos(a) - left * math.sin(a)
        y = pose.y + ahead * math.sin(a) + left * math.cos(a)
        return x, y, pose.heading + facing

    def pose_from_marker(self, mark: "Landmark", forward: float, right: float, facing: float) -> Pose:
        """Where the robot must be to see `mark` like this."""
        heading = mark.facing - facing
        a = math.radians(heading)
        ahead, left = forward + self.cfg.camera_offset_m, -right
        x = mark.x - (ahead * math.cos(a) - left * math.sin(a))
        y = mark.y - (ahead * math.sin(a) + left * math.cos(a))
        return Pose(x, y, heading)

    def see_marker(
        self, marker_id: int, forward: float, right: float, imu_heading: float, facing: float = 180.0,
        correct: bool = True,
    ) -> dict:
        """A marker seen while the robot stands still (camera frame,
        metres). New markers are placed (averaging sightings, nearer ones
        count more); once anchored, a sighting corrects the robot's pose.
        Returns what was done. `correct` False: the graph gives the position,
        markers only find the robot when it is lost."""
        pose = self.pose(imu_heading)
        dist = math.hypot(forward, right)
        mark = self.landmarks.get(marker_id)
        if mark is None or not mark.anchored:
            if not self.localized:
                return {"id": marker_id, "action": "ignored (robot not located)"}
            x, y, f = self._marker_in_map(pose, forward, right, facing)
            mark = self.landmarks.setdefault(marker_id, Landmark(marker_id))
            mark.add(x, y, f, 1 / max(0.3, dist) ** 2)
            return {"id": marker_id, "action": "placing"}

        seen = self.pose_from_marker(mark, forward, right, facing)
        dx, dy = seen.x - pose.x, seen.y - pose.y
        dh = wrap_deg(seen.heading - pose.heading)
        if not self.localized:  # just booted, or lost: take the marker's word
            self.x, self.y = seen.x, seen.y
            self.heading_offset += dh
            self.localized = True
            self.unconfirmed_m = 0.0
            mark.outliers = 0
            return {"id": marker_id, "action": "located", "shift_m": [round(dx, 3), round(dy, 3)],
                    "turn_deg": round(dh, 1)}
        if math.hypot(dx, dy) > self.OUTLIER_M or abs(dh) > self.OUTLIER_DEG:
            mark.outliers += 1
            if mark.outliers >= self.MOVED_AFTER and self.unconfirmed_m > self.TRUSTED_M:
                mark.outliers = 0
                self.localized = False  # the next sighting locates the robot
                return {"id": marker_id, "action": "lost"}
            if mark.outliers >= self.MOVED_AFTER:  # moved: place it again
                del self.landmarks[marker_id]
                return {"id": marker_id, "action": "moved, forgotten"}
            return {"id": marker_id, "action": "outlier"}
        mark.outliers = 0
        self.unconfirmed_m = 0.0
        if not correct:
            return {"id": marker_id, "action": "seen"}
        # Pull part-way: near markers more; the heading gently (the gyro
        # is better over short times, the marker's angle is noisy).
        k = 0.25 * min(1.0, (0.8 / max(dist, 0.8)) ** 2)
        self.x += k * dx
        self.y += k * dy
        self.heading_offset += 0.3 * k * dh
        return {"id": marker_id, "action": "corrected", "shift_m": [round(k * dx, 3), round(k * dy, 3)]}

    def from_graph(self, x: float, y: float, heading_offset: float, markers: dict) -> None:
        """Position and markers (id -> x, y, sigma) from the graph (slam_live.py)."""
        self.x, self.y, self.heading_offset = x, y, heading_offset
        for k, m in markers.items():
            if k in self.landmarks:  # placed by see_marker, which way it faces included
                mark = self.landmarks[k]
                mark.x, mark.y, mark.sigma = m.x, m.y, m.sigma

    def landmarks_message(self, events: list | None = None) -> dict:
        return {"type": "landmarks", "landmarks": [m.as_dict() for m in self.landmarks.values()],
                "events": events or [], "localized": self.localized}

    # -- saved map (survives restarts) ----------------------------------------

    def save(self, path: Path, imu_heading: float) -> None:
        meta = {
            "cell_m": self.grid.cell,
            "size": self.grid.size,
            "pose": self.pose(imu_heading).as_dict(),
            "scans": self.scans,
            "landmarks": [
                {"id": m.id, "x": m.x, "y": m.y, "facing": m.facing, "weight": m.weight,
                 "sightings": m.sightings, "fx": m._fx, "fy": m._fy,
                 "sigma": m.sigma}
                for m in self.landmarks.values()
            ],
            "saved": time.strftime("%Y-%m-%d %H:%M:%S"),
        }
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".tmp.npz")
        np.savez_compressed(tmp, logodds=self.grid.logodds, overhead=self.grid.overhead,
                            meta=np.array(json.dumps(meta)))
        tmp.replace(path)  # never a half-written map

    def load(self, path: Path, imu_heading: float) -> bool:
        """Load a saved map. The robot may have been moved since: its saved
        pose is only a guess until a marker or a scan confirms it."""
        try:
            with np.load(path) as data:
                self._restore(data, imu_heading)
            return True
        except Exception:  # damaged (power cut while saving) or another format
            log.exception("unreadable map file %s", path)
            self.reset()
            return False

    def _restore(self, data, imu_heading: float) -> None:
        meta = json.loads(str(data["meta"]))
        if meta["size"] != self.grid.size or meta["cell_m"] != self.grid.cell:
            raise ValueError("saved with another map size")
        self.reset()
        self.grid.logodds[:] = data["logodds"]
        self.grid.overhead[:] = data["overhead"]
        self.scans = meta["scans"]
        for m in meta["landmarks"]:
            mark = Landmark(m["id"], m["x"], m["y"], m["facing"], m["weight"], m["sightings"])
            mark._fx, mark._fy = m["fx"], m["fy"]
            mark.sigma = m.get("sigma", mark.sigma)
            self.landmarks[mark.id] = mark
        p = meta["pose"]
        self.x, self.y = p["x"], p["y"]
        self.heading_offset = p["heading"] - imu_heading
        self.localized = False

    def message(self, imu_heading: float) -> dict:
        self.dirty = False
        return {
            "type": "map",
            "cell_m": self.grid.cell,
            "size": self.grid.size,
            "data": self.grid.encode(),
            "overhead": self.grid.encode_overhead(),
            "pose": self.pose(imu_heading).as_dict(),
            "scans": self.scans,
            "match": self.last_match,
            "landmarks": [m.as_dict() for m in self.landmarks.values()],
            "localized": self.localized,
        }


@dataclass
class Landmark:
    """An ArUco marker placed on the map from camera sightings."""

    id: int
    x: float = 0.0
    y: float = 0.0
    facing: float = 0.0  # deg, map frame: which way its front points
    weight: float = 0.0  # sum of the sightings' weights
    sightings: int = 0
    sigma: float = 0.10  # m, how sure x, y are; the graph's, once it has one
    outliers: int = 0  # consecutive sightings that disagreed
    _fx: float = 0.0  # weighted sum of the facing direction (unit vectors)
    _fy: float = 0.0

    def add(self, x: float, y: float, facing: float, w: float) -> None:
        total = self.weight + w
        self.x += (x - self.x) * w / total
        self.y += (y - self.y) * w / total
        self._fx += w * math.cos(math.radians(facing))
        self._fy += w * math.sin(math.radians(facing))
        self.facing = math.degrees(math.atan2(self._fy, self._fx))
        self.weight, self.sightings = total, self.sightings + 1

    @property
    def anchored(self) -> bool:
        return self.sightings >= Mapper.FREEZE_SIGHTINGS

    def as_dict(self) -> dict:
        return {"id": self.id, "x": round(self.x, 3), "y": round(self.y, 3),
                "facing": round(self.facing, 1), "n": self.sightings, "anchored": self.anchored}
