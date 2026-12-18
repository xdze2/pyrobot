"""VL53L5CX 8x8 time-of-flight sensor, read in a background thread."""

import ctypes
import logging
import threading
import time
from typing import Callable

import vl53l5cx_ctypes as vl53l5cx

from pyrobot.config import Config

log = logging.getLogger(__name__)

# vl53l5cx-ctypes 0.0.3 bug: these C functions return pointers but no
# restype is declared, so ctypes truncates them to a 32-bit int. That only
# works by luck in the main thread (low heap addresses) and segfaults in a
# thread. A pointer restype keeps the full address and passes it back as is.
for _fn in ("get_configuration", "get_motion_configuration"):
    getattr(vl53l5cx._VL53, _fn).restype = ctypes.POINTER(ctypes.c_uint8)

VALID_STATUS = {vl53l5cx.STATUS_RANGE_VALID, vl53l5cx.STATUS_RANGE_VALID_LARGE_PULSE}


class Tof:
    """Frames: {"t": monotonic s, "distance": [64 mm], "valid": [64 bool]}.

    Zone order is row by row; row 0 is the top and column 0 the left of
    the camera image (checked against the camera on the robot).
    """

    def __init__(self, cfg: Config):
        self._cfg = cfg
        self._running = False
        self._thread: threading.Thread | None = None

    def start(self, on_frame: Callable[[dict], None]) -> None:
        self._running = True
        self._thread = threading.Thread(
            target=self._run, args=(on_frame,), name="tof", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=2)

    def _run(self, on_frame: Callable[[dict], None]) -> None:
        try:
            sensor = vl53l5cx.VL53L5CX()  # uploads the sensor firmware, ~1 s
            sensor.set_resolution(8 * 8)
            sensor.set_ranging_frequency_hz(self._cfg.tof_frequency_hz)
            sensor.start_ranging()
            log.info("time-of-flight ranging at %s Hz", self._cfg.tof_frequency_hz)
        except Exception:
            log.exception("time-of-flight init failed")
            return

        failing = False
        while self._running:
            try:
                if not sensor.data_ready():
                    time.sleep(0.005)
                    continue
                data = sensor.get_data()
            except Exception:  # I2C glitch: keep trying
                if not failing:
                    log.exception("time-of-flight read error, retrying")
                failing = True
                time.sleep(0.05)
                continue
            if failing:
                log.info("time-of-flight reads work again")
                failing = False
            on_frame(
                {
                    "t": time.monotonic(),
                    "distance": [int(d) for d in data.distance_mm[0][:64]],
                    "valid": [s in VALID_STATUS for s in data.target_status[0][:64]],
                }
            )
        sensor.stop_ranging()
