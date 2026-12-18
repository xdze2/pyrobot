"""Simulated hardware, to develop the web app without the robot."""

import io
import logging
import math
import threading
import time
from typing import Callable

from pyrobot.config import Config

log = logging.getLogger(__name__)


class SimMotors:
    def __init__(self):
        self.left = 0.0
        self.right = 0.0

    def set(self, left: float, right: float) -> None:
        self.left, self.right = left, right

    def stop(self) -> None:
        self.set(0.0, 0.0)

    def close(self) -> None:
        self.stop()


class _Ticker:
    """Calls `produce()` at a fixed rate in a thread."""

    def __init__(self, hz: float, produce: Callable[[], None], name: str):
        self._period = 1 / hz
        self._produce = produce
        self._running = False
        self._thread = threading.Thread(target=self._run, name=name, daemon=True)

    def start(self) -> None:
        self._running = True
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        self._thread.join(timeout=2)

    def _run(self) -> None:
        while self._running:
            self._produce()
            time.sleep(self._period)


class SimTof:
    """A wall that slowly comes closer and moves away again."""

    def __init__(self, cfg: Config):
        self._hz = cfg.tof_frequency_hz
        self._ticker: _Ticker | None = None

    def start(self, on_frame: Callable[[dict], None]) -> None:
        def produce():
            t = time.monotonic()
            base = 800 + 600 * math.sin(t / 3)
            distance = [
                int(base + 60 * (col - 3.5) + 30 * math.sin(t + row))
                for row in range(8)
                for col in range(8)
            ]
            valid = [not (row == 0 and col < 2) for row in range(8) for col in range(8)]
            on_frame({"t": t, "distance": distance, "valid": valid})

        self._ticker = _Ticker(self._hz, produce, "sim-tof")
        self._ticker.start()

    def stop(self) -> None:
        if self._ticker:
            self._ticker.stop()


class SimImu:
    """Heading from the simulated wheel powers, with a dead zone and lag.

    Same interface as hardware.imu.Imu (state, set_motors_stopped...).
    """

    # Measured on the robot (see control.py).
    DEAD_ZONE = 0.20  # wheel power below which the robot does not turn
    DPS_PER_POWER = 200.0  # spin rate per unit of power above the dead zone
    TIME_CONSTANT_S = 0.05  # how fast the rate follows the command

    def __init__(self, cfg: Config, motors: SimMotors):
        from pyrobot.hardware.imu import ImuState

        self._state_cls = ImuState
        self._motors = motors
        self._hz = cfg.imu_rate_hz
        self._ticker: _Ticker | None = None
        self._heading = 0.0
        self._rate = 0.0
        self._last = time.monotonic()
        self.state = ImuState(self._last, calibrated=True)

    def start(self) -> None:
        self._last = time.monotonic()
        self._ticker = _Ticker(self._hz, self._step, "sim-imu")
        self._ticker.start()

    def stop(self) -> None:
        if self._ticker:
            self._ticker.stop()

    def set_motors_stopped(self, stopped: bool) -> None:
        pass

    def reset_heading(self) -> None:
        self._heading = 0.0

    def _step(self) -> None:
        t = time.monotonic()
        dt, self._last = t - self._last, t
        diff = (self._motors.right - self._motors.left) / 2  # > 0 turns left
        if abs(diff) < self.DEAD_ZONE:
            target = 0.0
        else:
            target = math.copysign(abs(diff) - self.DEAD_ZONE, diff) * self.DPS_PER_POWER
        self._rate += (target - self._rate) * min(1.0, dt / self.TIME_CONSTANT_S)
        self._heading += self._rate * dt
        self.state = self._state_cls(t, self._heading, self._rate, 0.0, True)


class SimCamera:
    """Generated frames; needs Pillow (`uv sync --extra sim`)."""

    def __init__(self, cfg: Config):
        self._size = cfg.camera_size
        self._fps = cfg.camera_fps
        self._ticker: _Ticker | None = None

    def start(self, on_frame: Callable[[bytes], None]) -> None:
        try:
            from PIL import Image, ImageDraw
        except ImportError:
            log.warning("Pillow not installed: simulated camera disabled")
            return
        w, h = self._size

        def produce():
            t = time.monotonic()
            img = Image.new("RGB", self._size, (40, 44, 52))
            draw = ImageDraw.Draw(img)
            horizon = h // 2
            draw.rectangle([0, horizon, w, h], fill=(90, 80, 70))
            x = int(w / 2 + w / 3 * math.sin(t / 2))
            draw.rectangle([x - 60, horizon - 120, x + 60, horizon + 40], fill=(200, 120, 60))
            draw.text((10, 10), f"SIMULATION  t={t:.1f}", fill=(255, 255, 255))
            buf = io.BytesIO()
            img.save(buf, "JPEG", quality=70)
            on_frame(buf.getvalue())

        self._ticker = _Ticker(self._fps, produce, "sim-camera")
        self._ticker.start()

    def stop(self) -> None:
        if self._ticker:
            self._ticker.stop()
