"""Drive commands, closed-loop goals and the safety stop (watchdog)."""

import asyncio
import time
from typing import Callable

from pyrobot.config import Config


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
        self.left = 0.0
        self.right = 0.0
        self.watchdog_stops = 0
        self.stopped_since: float | None = clock()  # wheels at rest since
        self.goal = None  # e.g. control.Turn, updated by control_loop()
        self.on_goal_done: Callable[[dict], None] | None = None

    @property
    def handled(self) -> bool:
        """Lifted or tilted (from the IMU): the wheels must not turn."""
        return self.imu is not None and self.imu.state.handled

    def drive(self, speed: float, turn: float) -> None:
        """Must be repeated more often than `command_timeout_s`."""
        self.cancel_goal("manual")
        if self.handled:
            self._set(0.0, 0.0)
            return
        left, right = mix(speed, turn)
        self._set(left * self._cfg.max_power, right * self._cfg.max_power)
        self._last_command = self._clock()

    def stop(self) -> None:
        self.cancel_goal("stopped")
        self._set(0.0, 0.0)

    # -- closed-loop goals --------------------------------------------------

    def start_goal(self, goal) -> None:
        if self.imu is None or not self.imu.state.calibrated:
            raise RuntimeError("no heading: the IMU is not ready")
        if self.handled:
            raise RuntimeError("the robot is lifted or tilted")
        self.cancel_goal("replaced")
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
        if self.handled:
            if self.goal is not None:
                self.cancel_goal("lifted")
            elif self.left or self.right:
                self._set(0.0, 0.0)
            return
        if self.goal is None:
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
            self.control_step()
            await asyncio.sleep(period)

    def _goal_done(self, result: dict) -> None:
        if self.on_goal_done is not None:
            self.on_goal_done(result)

    def check_watchdog(self) -> bool:
        """Stop if moving without a fresh command. True if it stopped."""
        if self.goal is not None:
            return False  # goals have their own timeout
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
