"""Drive commands and the safety stop (watchdog)."""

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

    def drive(self, speed: float, turn: float) -> None:
        """Must be repeated more often than `command_timeout_s`."""
        left, right = mix(speed, turn)
        self._set(left * self._cfg.max_power, right * self._cfg.max_power)
        self._last_command = self._clock()

    def stop(self) -> None:
        self._set(0.0, 0.0)

    def check_watchdog(self) -> bool:
        """Stop if moving without a fresh command. True if it stopped."""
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
            state |= {"heading": round(s.heading, 2), "rate": round(s.rate, 2)}
        return state

    def _set(self, left: float, right: float) -> None:
        self.left, self.right = left, right
        self._motors.set(left, right)
        if self.imu is not None:
            self.imu.set_motors_stopped(left == 0.0 and right == 0.0)
