"""Closed-loop goals run by the robot (turn by an angle, ...).

A goal is updated at a fixed rate with the IMU heading and rate, and
returns wheel powers, or None when it is finished. Angles in degrees,
counter-clockwise (left) positive, like the IMU heading.

Measured on the robot (spin in place): the wheels do nothing below ~0.20
power, then the rate is ~200 deg/s per unit of power above it; braking
stops a spin within ~0.08 s.

Driving straight (measured against an ArUco marker): same dead zone, then
~0.24 m/s per unit of power, reached almost at once. The wheels are 12 cm
apart (measured), so the spin rate means ~0.21 m/s per unit of power: the
wheels lose ~14 % when spinning (the skid scrubs sideways). Open loop, the
robot curves ~9 deg/s (one wheel ~25 % weaker, or the skid dragging), so
straight lines need the gyro.
"""

import math
from dataclasses import dataclass, field


def wrap180(angle: float) -> float:
    """Angle in (-180, 180]."""
    a = math.fmod(angle + 180.0, 360.0)
    if a <= 0:
        a += 360.0
    return a - 180.0


@dataclass
class TurnGains:
    # The robot brakes almost instantly (~1.5 deg of coasting at 56 deg/s),
    # so it can approach the target hard; kp 0.05 starts to overshoot.
    kp: float = 0.035  # power per degree of error
    kd: float = 0.0008  # power per deg/s of rate (damping)
    # Dead zone measured at ~0.20 power, but on a real floor (and with a
    # cable dragging) the robot crawls up to ~0.27: push a bit harder.
    min_power: float = 0.25  # to get past the dead zone
    max_power: float = 0.60
    tolerance_deg: float = 1.5  # accepted final error
    brake_deg: float = 0.5  # stop pushing closer than this
    still_rate_dps: float = 4.0
    settle_s: float = 0.25  # must stay on target this long
    stall_boost_per_s: float = 0.6  # extra power per second while stuck
    stuck_s: float = 1.5  # give up if still not moving after this long
    timeout_s: float = 6.0


@dataclass
class Turn:
    """Spin in place to `target` (absolute heading, degrees).

    Always takes the shortest way: a 270 deg turn left ends as 90 deg right.
    """

    target: float
    gains: TurnGains = field(default_factory=TurnGains)
    kind: str = "turn"

    _start_t: float | None = None
    _on_target_since: float | None = None
    _stall_since: float | None = None
    result: dict | None = None

    def update(self, heading: float, rate: float, t: float) -> tuple[float, float] | None:
        g = self.gains
        if self._start_t is None:
            self._start_t = t
        error = wrap180(self.target - heading)
        stopped = abs(rate) <= g.still_rate_dps

        if t - self._start_t > g.timeout_s:
            ok = abs(error) <= g.tolerance_deg and stopped
            return self._finish(heading, t, "done" if ok else "timeout")

        # Push towards the target until very close.
        if abs(error) > g.brake_deg:
            u = g.kp * error - g.kd * rate
            if u * error > 0:  # (otherwise damping says slow down: brake)
                self._on_target_since = None
                # Stuck in the dead zone (friction): push harder over time.
                if stopped:
                    self._stall_since = self._stall_since if self._stall_since is not None else t
                    if t - self._stall_since > g.stuck_s:  # e.g. cable under a wheel
                        return self._finish(heading, t, "stuck")
                    u += math.copysign(g.stall_boost_per_s * (t - self._stall_since), u)
                else:
                    self._stall_since = None
                spin = math.copysign(min(g.max_power, g.min_power + abs(u)), u)
                return (-spin, spin)  # left wheel back, right forward = turn left

        # Braking: done once stopped within tolerance for a little while.
        self._stall_since = None
        if abs(error) <= g.tolerance_deg and stopped:
            if self._on_target_since is None:
                self._on_target_since = t
            if t - self._on_target_since >= g.settle_s:
                return self._finish(heading, t, "done")
        else:
            self._on_target_since = None
        return (0.0, 0.0)

    def _finish(self, heading: float, t: float, status: str) -> None:
        self.result = {
            "kind": self.kind,
            "status": status,
            "target": round(self.target, 2),
            "heading": round(heading, 2),
            "error": round(wrap180(self.target - heading), 2),
            "duration": round(t - self._start_t if self._start_t is not None else 0.0, 2),
        }
        return None


@dataclass
class DriveGains:
    power: float = 0.45  # cruising wheel power (~60 mm/s)
    # Speed model for the distance (no encoders): v = k * (power - dead zone)
    dead_zone: float = 0.20
    m_per_s_per_power: float = 0.24
    # Heading hold: steering power per degree of error, per deg/s of rate,
    # and per degree-second (cancels the steady pull of the weaker wheel).
    kp: float = 0.03
    kd: float = 0.0008
    ki: float = 0.03
    max_steer: float = 0.20
    max_integral: float = 0.12  # steering power from the integral term
    settle_s: float = 0.2  # braking time at the end
    timeout_margin_s: float = 3.0


@dataclass
class Straight:
    """Drive `distance` metres (negative = backward) holding `heading`.

    The distance comes from the speed model, not measured: it drifts with
    the floor and the battery (check with scripts/motion_check.py).
    """

    distance: float
    heading: float
    gains: DriveGains = field(default_factory=DriveGains)
    kind: str = "straight"

    _start_t: float | None = None
    _last_t: float | None = None
    _travelled: float = 0.0
    _integral: float = 0.0
    _braking_since: float | None = None
    result: dict | None = None

    @property
    def target(self) -> float:
        return self.distance

    def progress(self) -> dict:
        """For a cancelled drive: how far it got (estimated)."""
        return {"distance": round(math.copysign(self._travelled, self.distance), 3)}

    def update(self, heading: float, rate: float, t: float) -> tuple[float, float] | None:
        g = self.gains
        if self._start_t is None:
            self._start_t = self._last_t = t
        dt, self._last_t = t - self._last_t, t
        error = wrap180(self.heading - heading)

        if self._braking_since is not None:
            if t - self._braking_since >= g.settle_s:
                return self._finish(heading, t, "done")
            return (0.0, 0.0)

        speed = g.m_per_s_per_power * max(0.0, g.power - g.dead_zone)
        if t - self._start_t > abs(self.distance) / speed + g.timeout_margin_s:
            return self._finish(heading, t, "timeout")

        # Distance from the power applied during the last step.
        self._travelled += speed * dt
        if self._travelled >= abs(self.distance):
            self._braking_since = t
            return (0.0, 0.0)

        # Heading hold: error > 0 means turn left, i.e. right wheel faster.
        self._integral += error * dt
        limit = g.max_integral / g.ki
        self._integral = max(-limit, min(limit, self._integral))
        steer = g.kp * error - g.kd * rate + g.ki * self._integral
        steer = max(-g.max_steer, min(g.max_steer, steer))
        p = math.copysign(g.power, self.distance)
        return (p - steer, p + steer)

    def _finish(self, heading: float, t: float, status: str) -> None:
        travelled = math.copysign(self._travelled, self.distance)
        self.result = {
            "kind": self.kind,
            "status": status,
            "target": round(self.distance, 3),
            "distance": round(travelled, 3),  # estimated, from the speed model
            "heading_error": round(wrap180(self.heading - heading), 2),
            "duration": round(t - self._start_t if self._start_t is not None else 0.0, 2),
        }
        return None


@dataclass
class Scan:
    """Turn to each heading in turn, stop, and collect ToF frames there.

    `on_tof()` must be fed the ToF frames while the goal runs. At the end
    `readings` holds (heading, distance[64], valid[64]) per stop, each the
    median of a few frames. `final` is a heading to return to afterwards.
    """

    headings: list[float]
    final: float | None = None
    frames_per_stop: int = 3
    settle_s: float = 0.35  # after the turn: ToF settled, markers seen
    stop_timeout_s: float = 2.0  # no ToF frames: give up
    kind: str = "scan"

    readings: list = field(default_factory=list)
    result: dict | None = None
    _index: int = 0
    _turn: Turn | None = None
    _dwell_since: float | None = None
    _collecting: bool = False
    _frames: list = field(default_factory=list)
    _heading: float = 0.0
    _start_t: float | None = None

    @property
    def target(self) -> float:
        return float(len(self.headings))

    def progress(self) -> dict:
        return {"stops": len(self.readings)}

    def on_tof(self, frame: dict) -> None:
        if self._collecting:
            self._frames.append(frame)

    def update(self, heading: float, rate: float, t: float) -> tuple[float, float] | None:
        from pyrobot.mapping import median_frame  # numpy only when scanning

        if self._start_t is None:
            self._start_t = t
        self._heading = heading
        if self._dwell_since is None:
            if self._turn is None:
                if self._index < len(self.headings):
                    goal = self.headings[self._index]
                elif self.final is not None:
                    goal = self.final
                else:
                    return self._finish(t, "done")
                self._turn = Turn(target=goal)
            out = self._turn.update(heading, rate, t)
            if out is not None:
                return out
            status = self._turn.result["status"]
            self._turn = None
            if status != "done":
                return self._finish(t, f"turn {status}")
            if self._index >= len(self.headings):  # back at `final`
                return self._finish(t, "done")
            self._dwell_since, self._frames = t, []
            return (0.0, 0.0)

        # Stopped at a heading: wait, then collect frames.
        if t - self._dwell_since >= self.settle_s:
            self._collecting = True
        if len(self._frames) >= self.frames_per_stop:
            self._collecting = False
            self.readings.append((heading, *median_frame(self._frames)))
            self._index += 1
            self._dwell_since = None
            return (0.0, 0.0)
        if t - self._dwell_since > self.stop_timeout_s:
            return self._finish(t, "no tof")
        return (0.0, 0.0)

    def _finish(self, t: float, status: str) -> None:
        self._collecting = False
        self.result = {
            "kind": self.kind,
            "status": status,
            "target": self.target,
            "stops": len(self.readings),
            "duration": round(t - self._start_t if self._start_t is not None else 0.0, 2),
        }
        return None
