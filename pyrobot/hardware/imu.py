"""MPU6050 gyro: heading (yaw) of the robot, read in a background thread.

The chip is mounted upside down and slightly tilted, so instead of picking
an axis, the gravity direction is measured at start-up and the gyro vector
is projected on "up". Heading is in degrees, counter-clockwise positive.

The gyro offset (bias, ~1 deg/s here, i.e. ~40 deg/min of drift) is
averaged at start-up and re-estimated whenever the robot is still.
"""

import logging
import math
import struct
import threading
import time

from smbus2 import SMBus

from pyrobot.config import Config

log = logging.getLogger(__name__)

ADDRESS = 0x68
PWR_MGMT_1, SMPLRT_DIV, CONFIG, GYRO_CONFIG, ACCEL_CONFIG = 0x6B, 0x19, 0x1A, 0x1B, 0x1C
ACCEL_XOUT_H, WHO_AM_I = 0x3B, 0x75
GYRO_LSB_PER_DPS = 65.5  # +-500 deg/s range
ACCEL_LSB_PER_G = 16384.0  # +-2 g range


class ImuState:
    """Latest values, safe to read from any thread (replaced atomically)."""

    __slots__ = ("t", "heading", "rate", "bias", "calibrated", "handled")

    def __init__(
        self, t=0.0, heading=0.0, rate=0.0, bias=0.0, calibrated=False, handled=False
    ):
        self.handled = handled  # lifted / tilted / tipped over
        self.t = t
        self.heading = heading  # deg, unwrapped (keeps counting past 360)
        self.rate = rate  # deg/s, bias removed
        self.bias = bias  # deg/s
        self.calibrated = calibrated


class StillnessTracker:
    """Re-estimates the gyro bias while the robot is not moving.

    `still` is decided by the caller (motors off for a while) and checked
    against the gyro itself: a rate far from the bias means it is moving
    anyway (pushed by hand, cable pulling...).
    """

    def __init__(self, window_s: float = 1.0, max_rate_dps: float = 1.5):
        self.window_s = window_s
        self.max_rate = max_rate_dps
        self._samples: list[tuple[float, float]] = []

    def add(self, t: float, raw_rate: float, bias: float, still: bool) -> float | None:
        """Returns a new bias when a full still window has been seen."""
        if not still or abs(raw_rate - bias) > self.max_rate:
            self._samples.clear()
            return None
        self._samples.append((t, raw_rate))
        if t - self._samples[0][0] < self.window_s:
            return None
        new_bias = sum(r for _, r in self._samples) / len(self._samples)
        self._samples.clear()
        return new_bias


class HandlingDetector:
    """Detects the robot being lifted, tilted or tipped over.

    Main signal: rotation around the horizontal axes (pitch/roll rate),
    which driving on a flat floor does not produce. Backup: the low-passed
    gravity direction leaving "up" (robot held still at an angle). The
    accelerometer alone would also see hard braking, hence the low-pass.
    Stays set until the robot has been flat and steady for `clear_s`.
    """

    def __init__(
        self,
        max_tilt_rate_dps: float = 40.0,
        max_tilt_deg: float = 15.0,
        tilt_time_constant_s: float = 0.3,
        clear_s: float = 1.0,
    ):
        self.max_tilt_rate = max_tilt_rate_dps
        self.cos_max_tilt = math.cos(math.radians(max_tilt_deg))
        self.tau = tilt_time_constant_s
        self.clear_s = clear_s
        self.handled = False
        self._acc_lp: list[float] | None = None
        self._calm_since: float | None = None
        self._last_t: float | None = None

    def update(self, t: float, acc, gyro, up) -> bool:
        dt = 0.0 if self._last_t is None else t - self._last_t
        self._last_t = t
        if self._acc_lp is None:
            self._acc_lp = list(acc)
        else:
            k = min(1.0, dt / self.tau)
            self._acc_lp = [a + k * (b - a) for a, b in zip(self._acc_lp, acc)]

        yaw = sum(g * u for g, u in zip(gyro, up))
        tilt_rate = math.sqrt(max(0.0, sum(g * g for g in gyro) - yaw * yaw))
        norm = math.sqrt(sum(a * a for a in self._acc_lp)) or 1.0
        cos_tilt = sum(a * u for a, u in zip(self._acc_lp, up)) / norm

        bad = tilt_rate > self.max_tilt_rate or cos_tilt < self.cos_max_tilt
        if bad:
            self.handled = True
            self._calm_since = None
        elif self.handled:
            if self._calm_since is None:
                self._calm_since = t
            elif t - self._calm_since >= self.clear_s:
                self.handled = False
        return self.handled


class Imu:
    def __init__(self, cfg: Config):
        self._cfg = cfg
        self._bus = SMBus(1)
        who = self._bus.read_byte_data(ADDRESS, WHO_AM_I)
        if who != 0x68:
            raise RuntimeError(f"MPU6050 not found (WHO_AM_I={who:#x})")
        self.state = ImuState()
        self._running = False
        self._thread: threading.Thread | None = None
        self._still_since: float | None = None  # set by the robot
        self._reset_requested = False

    # -- called from other threads ---------------------------------------

    def start(self) -> None:
        self._running = True
        self._thread = threading.Thread(target=self._run, name="imu", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=2)
        self._bus.close()

    def set_motors_stopped(self, stopped: bool) -> None:
        """The robot tells when the motors are off (bias can be updated)."""
        if not stopped:
            self._still_since = None
        elif self._still_since is None:
            self._still_since = time.monotonic()

    def _motors_still(self, t: float) -> bool:
        # One read: the event loop may clear it at any moment.
        since = self._still_since
        return since is not None and t - since > 0.5

    def reset_heading(self) -> None:
        self._reset_requested = True

    # -- thread ------------------------------------------------------------

    def _setup(self) -> None:
        w = self._bus.write_byte_data
        w(ADDRESS, PWR_MGMT_1, 0x01)  # wake up, clock from the X gyro PLL
        time.sleep(0.1)
        w(ADDRESS, CONFIG, 0x03)  # low-pass ~44 Hz
        w(ADDRESS, SMPLRT_DIV, 4)  # 1 kHz / 5 = 200 Hz
        w(ADDRESS, GYRO_CONFIG, 0x08)  # +-500 deg/s
        w(ADDRESS, ACCEL_CONFIG, 0x00)  # +-2 g
        time.sleep(0.1)

    def _read(self) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
        data = self._bus.read_i2c_block_data(ADDRESS, ACCEL_XOUT_H, 14)
        ax, ay, az, _temp, gx, gy, gz = struct.unpack(">7h", bytes(data))
        acc = (ax / ACCEL_LSB_PER_G, ay / ACCEL_LSB_PER_G, az / ACCEL_LSB_PER_G)
        gyro = (gx / GYRO_LSB_PER_DPS, gy / GYRO_LSB_PER_DPS, gz / GYRO_LSB_PER_DPS)
        return acc, gyro

    def _calibrate(self, duration_s: float) -> tuple[tuple[float, float, float], float]:
        """Average at rest: the up direction and the bias around it."""
        acc_sum, gyro_sum, n = [0.0] * 3, [0.0] * 3, 0
        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            acc, gyro = self._read()
            for i in range(3):
                acc_sum[i] += acc[i]
                gyro_sum[i] += gyro[i]
            n += 1
            time.sleep(0.005)
        norm = math.sqrt(sum(a * a for a in acc_sum))
        up = tuple(a / norm for a in acc_sum)  # at rest, accel reads +1 g up
        bias = sum(g / n * u for g, u in zip(gyro_sum, up))
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, abs(up[2])))))
        log.info("imu calibrated: up=%s (tilt %.1f deg), bias %.3f deg/s",
                 tuple(round(u, 3) for u in up), tilt, bias)
        return up, bias

    def _run(self) -> None:
        try:
            self._setup()
            up, bias = self._calibrate(self._cfg.imu_calibration_s)
        except Exception:
            log.exception("imu init failed")
            return

        tracker = StillnessTracker()
        handling = HandlingDetector()
        heading = 0.0
        last_t = time.monotonic()
        period = 1 / self._cfg.imu_rate_hz
        self.state = ImuState(last_t, heading, 0.0, bias, True)

        while self._running:
            try:
                acc, gyro = self._read()
            except OSError:
                log.warning("imu read error")
                time.sleep(period)
                continue
            t = time.monotonic()
            raw = sum(g * u for g, u in zip(gyro, up))  # rate around "up"
            rate = raw - bias
            heading += rate * (t - last_t)
            last_t = t

            if self._reset_requested:
                heading, self._reset_requested = 0.0, False

            handled = handling.update(t, acc, gyro, up)
            still = not handled and self._motors_still(t)
            new_bias = tracker.add(t, raw, bias, still)
            if new_bias is not None:
                bias = 0.7 * bias + 0.3 * new_bias  # move gently

            self.state = ImuState(t, heading, rate, bias, True, handled)
            time.sleep(max(0.0, period - (time.monotonic() - t)))
