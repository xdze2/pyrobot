"""Drive commands, closed-loop goals and the safety stop (watchdog)."""

import asyncio
import logging
import time
from typing import Callable

from pyrobot.config import Config
from pyrobot.control import DriveGains, wrap180

log = logging.getLogger(__name__)


def mix(speed: float, turn: float) -> tuple[float, float]:
    """Speed and turn (-1..1, turn > 0 = right) to left/right wheel power.

    When a wheel would exceed 1, both are scaled down to keep the curve.
    """
    speed = max(-1.0, min(1.0, speed))
    turn = max(-1.0, min(1.0, turn))
    left, right = speed + turn, speed - turn
    scale = max(1.0, abs(left), abs(right))
    return left / scale, right / scale


class Robot:
    def __init__(
        self, motors, cfg: Config, clock: Callable[[], float] = time.monotonic, imu=None
    ):
        self._motors = motors
        self.imu = imu
        self._cfg = cfg
        self._clock = clock
        self._last_command = -float("inf")
        self._last_contact = -float("inf")  # sign of life from the goal's owner
        self._last_control = -float("inf")  # last control_step()
        self.left = 0.0
        self.right = 0.0
        self.watchdog_stops = 0
        self.stopped_since: float | None = clock()  # wheels at rest since
        self.goal = None  # e.g. control.Turn, updated by control_loop()
        # Manual driving straight (no turn): the gyro holds the heading.
        self._hold: dict | None = None
        self._hold_gains = DriveGains()
        self.on_goal_done: Callable[[dict], None] | None = None

    @property
    def handled(self) -> bool:
        """Lifted or tilted (from the IMU): the wheels must not turn."""
        return self.imu is not None and self.imu.state.handled

    @property
    def imu_ready(self) -> bool:
        """The heading is calibrated and fresh (the IMU still answers)."""
        if self.imu is None:
            return False
        s = self.imu.state
        return s.calibrated and self._clock() - s.t <= self._cfg.imu_timeout_s

    def heartbeat(self) -> None:
        """Whoever started the goal is still there; must be repeated more
        often than `contact_timeout_s`, or the goal is stopped."""
        self._last_contact = self._clock()

    def drive(self, speed: float, turn: float) -> None:
        """Must be repeated more often than `command_timeout_s`.

        Straight (turn 0), the gyro holds the heading the robot had when it
        started going straight; any turn releases the hold."""
        self.cancel_goal("manual")
        if self.handled:
            self._hold = None
            self._set(0.0, 0.0)
            return
        self._last_command = self._clock()
        if turn == 0 and speed != 0 and self.imu_ready:
            power = max(-1.0, min(1.0, speed)) * self._cfg.max_power
            if self._hold is None or (self._hold["power"] > 0) != (power > 0):
                self._hold = {"heading": self.imu.state.heading, "integral": 0.0,
                              "t": self._clock()}
            self._hold["power"] = power
            self._apply_hold()
            return
        self._hold = None
        left, right = mix(speed, turn)
        self._set(left * self._cfg.max_power, right * self._cfg.max_power)

    def _apply_hold(self) -> None:
        h, g, s = self._hold, self._hold_gains, self.imu.state
        now = self._clock()
        dt, h["t"] = min(0.1, now - h["t"]), now
        error = wrap180(h["heading"] - s.heading)
        limit = g.max_integral / g.ki
        h["integral"] = max(-limit, min(limit, h["integral"] + error * dt))
        steer = g.kp * error - g.kd * s.rate + g.ki * h["integral"]
        steer = max(-g.max_steer, min(g.max_steer, steer))
        cap = self._cfg.max_power
        p = h["power"]
        self._set(max(-cap, min(cap, p - steer)), max(-cap, min(cap, p + steer)))

    def stop(self) -> None:
        self.cancel_goal("stopped")
        self._hold = None
        self._set(0.0, 0.0)

    # -- closed-loop goals --------------------------------------------------

    def start_goal(self, goal) -> None:
        self._hold = None
        if not self.imu_ready:
            raise RuntimeError("no heading: the IMU is not ready")
        if self.handled:
            raise RuntimeError("the robot is lifted or tilted")
        self.cancel_goal("replaced")
        self._last_contact = self._last_control = self._clock()
        self.goal = goal

    def cancel_goal(self, reason: str) -> None:
        goal, self.goal = self.goal, None
        if goal is None:
            return
        self._set(0.0, 0.0)
        result = {"kind": goal.kind, "status": reason, "target": round(goal.target, 2)}
        if hasattr(goal, "progress"):
            result |= goal.progress()
        self._goal_done(result)

    def control_step(self) -> None:
        self._last_control = self._clock()
        if self.handled:
            if self.goal is not None:
                self.cancel_goal("lifted")
            elif self.left or self.right:
                self._set(0.0, 0.0)
            return
        if self.goal is None:
            if self._hold is not None and not self.imu_ready:
                self._hold = None  # no heading to hold any more
            if self._hold is not None and (self.left or self.right):
                self._apply_hold()  # between the page's drive commands
            return
        if not self.imu_ready:
            self.cancel_goal("imu lost")
            return
        s = self.imu.state
        out = self.goal.update(s.heading, s.rate, self._clock())
        if out is None:
            goal, self.goal = self.goal, None
            self._set(0.0, 0.0)
            self._goal_done(goal.result)
        else:
            cap = self._cfg.max_power
            left, right = (max(-cap, min(cap, w)) for w in out)
            self._set(left, right)

    async def control_loop(self) -> None:
        period = 1 / self._cfg.control_rate_hz
        while True:
            try:
                self.control_step()
            except Exception:
                log.exception("control step failed, stopping")
                self._abort()
            await asyncio.sleep(period)

    def _abort(self) -> None:
        """Drop the goal after an error, without calling into it again."""
        goal, self.goal = self.goal, None
        self._hold = None
        try:
            self._set(0.0, 0.0)
        except Exception:
            log.exception("could not stop the motors")
        if goal is not None:
            self._goal_done({"kind": goal.kind, "status": "error"})

    def _goal_done(self, result: dict) -> None:
        if self.on_goal_done is not None:
            try:
                self.on_goal_done(result)
            except Exception:  # reporting must never get in the way of stopping
                log.exception("goal report failed")

    def check_watchdog(self) -> bool:
        """Stop if moving without a fresh command, or if a goal runs without
        its owner or the control loop. True if it stopped."""
        if self.goal is not None:
            now = self._clock()
            if now - self._last_control > self._cfg.control_timeout_s:
                reason = "control loop stopped"
            elif now - self._last_contact > self._cfg.contact_timeout_s:
                reason = "connection lost"
            else:
                return False
            self.cancel_goal(reason)
            self.watchdog_stops += 1
            return True
        moving = self.left != 0.0 or self.right != 0.0
        if moving and self._clock() - self._last_command > self._cfg.command_timeout_s:
            self.stop()
            self.watchdog_stops += 1
            return True
        return False

    async def watchdog_loop(self) -> None:
        while True:
            self.check_watchdog()
            await asyncio.sleep(0.05)

    def state(self) -> dict:
        state = {
            "left": round(self.left, 3),
            "right": round(self.right, 3),
            "watchdog_stops": self.watchdog_stops,
        }
        if self.imu is not None and self.imu.state.calibrated:
            s = self.imu.state
            state |= {"heading": round(s.heading, 2), "rate": round(s.rate, 2), "handled": s.handled}
        if self.goal is not None:
            state["goal"] = {"kind": self.goal.kind, "target": round(self.goal.target, 2)}
        return state

    def _set(self, left: float, right: float) -> None:
        if left == 0.0 and right == 0.0:
            if self.stopped_since is None:
                self.stopped_since = self._clock()
        else:
            self.stopped_since = None
        self.left, self.right = left, right
        self._motors.set(left, right)
        if self.imu is not None:
            self.imu.set_motors_stopped(left == 0.0 and right == 0.0)
