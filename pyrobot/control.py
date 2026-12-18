"""Closed-loop goals run by the robot (turn by an angle, ...).

A goal is updated at a fixed rate with the IMU heading and rate, and
returns wheel powers, or None when it is finished. Angles in degrees,
counter-clockwise (left) positive, like the IMU heading.

Measured on the robot (spin in place): the wheels do nothing below ~0.20
power, then the rate is ~200 deg/s per unit of power above it; braking
stops a spin within ~0.08 s.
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
