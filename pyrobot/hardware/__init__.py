"""Hardware drivers, real (Raspberry Pi) or simulated (laptop)."""

import logging
from dataclasses import dataclass
from typing import Any

from pyrobot.config import Config

log = logging.getLogger(__name__)


@dataclass
class Hardware:
    motors: Any  # .set(left, right), .stop(), .close()
    camera: Any | None  # .start(on_frame(jpeg: bytes)), .stop()
    tof: Any | None  # .start(on_frame(dict)), .stop()
    imu: Any | None = None  # .start(), .stop(), .state, .set_motors_stopped(b)


def create_hardware(cfg: Config, sim: bool = False) -> Hardware:
    if sim:
        from pyrobot.hardware.sim import SimCamera, SimImu, SimMotors, SimTof

        motors = SimMotors()
        return Hardware(motors, SimCamera(cfg), SimTof(cfg), SimImu(cfg, motors))

    from pyrobot.hardware.motors import Motors

    motors = Motors(cfg)  # no motors, no robot: let it fail loudly
    camera = _optional("camera", "pyrobot.hardware.camera", "Camera", cfg)
    tof = _optional("time-of-flight", "pyrobot.hardware.tof", "Tof", cfg)
    imu = _optional("imu", "pyrobot.hardware.imu", "Imu", cfg)
    return Hardware(motors, camera, tof, imu)


def _optional(name: str, module: str, cls: str, cfg: Config):
    """Sensors are optional: the robot can still be driven without them."""
    try:
        mod = __import__(module, fromlist=[cls])
        return getattr(mod, cls)(cfg)
    except Exception:
        log.exception("%s unavailable, continuing without it", name)
        return None
