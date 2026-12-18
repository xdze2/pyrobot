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
