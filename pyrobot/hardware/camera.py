"""Camera as a stream of JPEG frames, hardware-encoded by picamera2."""

import io
import logging
from typing import Callable

from picamera2 import Picamera2
from picamera2.encoders import MJPEGEncoder, Quality
from picamera2.outputs import FileOutput

from pyrobot.config import Config

log = logging.getLogger(__name__)


class _FrameSink(io.BufferedIOBase):
    """File-like object: picamera2 writes one complete JPEG per call."""

    def __init__(self, on_frame: Callable[[bytes], None]):
        super().__init__()
        self._on_frame = on_frame

    def writable(self) -> bool:
        return True

    def write(self, buf) -> int:
        self._on_frame(bytes(buf))
        return len(buf)


class Camera:
    def __init__(self, cfg: Config):
        self._cfg = cfg
        tuning = None
        if cfg.camera_tuning:
            try:
                tuning = Picamera2.load_tuning_file(cfg.camera_tuning)
            except RuntimeError:
                log.warning("tuning file %s not found, using default", cfg.camera_tuning)
        self._cam = Picamera2(tuning=tuning)

    def start(self, on_frame: Callable[[bytes], None]) -> None:
        config = self._cam.create_video_configuration(
            main={"size": self._cfg.camera_size},
            # Force the binned full-field-of-view sensor mode.
            raw={"size": self._cfg.camera_sensor_size},
            controls={"FrameRate": self._cfg.camera_fps},
        )
        self._cam.configure(config)
        self._cam.start_recording(
            MJPEGEncoder(), FileOutput(_FrameSink(on_frame)), quality=Quality.MEDIUM
        )
        log.info("camera streaming %s at %s fps", self._cfg.camera_size, self._cfg.camera_fps)

    def stop(self) -> None:
        self._cam.stop_recording()
        self._cam.close()
