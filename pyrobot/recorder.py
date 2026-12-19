"""Run recorder: samples robot state at a fixed rate into a JSONL file.

Used to tune and check the control loops: each row has the wheel powers,
the heading and rate from the IMU, and the latest ToF frame and marker
sightings when new ones arrived since the previous row. These carry their own
time `t` (same clock): the markers are known a moment after the image.
"""

import asyncio
import json
import re
import time
from pathlib import Path

from pyrobot.config import Config


class Recorder:
    def __init__(self, cfg: Config, robot):
        self._cfg = cfg
        self._robot = robot
        self._rows: list[dict] | None = None
        self._name = ""
        self._last_tof_t = None
        self._last_markers_t = None
        self.latest_tof: dict | None = None  # set by the server
        self.latest_markers: dict | None = None  # {"t", "seen": [...]}, idem

    @property
    def recording(self) -> bool:
        return self._rows is not None

    def start(self, name: str) -> None:
        self._name = re.sub(r"[^A-Za-z0-9_.-]", "_", name or "run")[:60]
        self._rows = []

    def stop(self) -> dict:
        rows, self._rows = self._rows or [], None
        folder = Path(self._cfg.record_dir).expanduser()
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f"{time.strftime('%Y%m%d-%H%M%S')}-{self._name}.jsonl"
        with path.open("w") as f:
            for row in rows:
                f.write(json.dumps(row) + "\n")
        return {"path": str(path), "rows": len(rows)}

    def sample(self) -> None:
        if self._rows is None:
            return
        row = {"t": round(time.monotonic(), 4), "left": self._robot.left, "right": self._robot.right}
        imu = self._robot.imu
        if imu is not None and imu.state.calibrated:
            s = imu.state
            row |= {"heading": round(s.heading, 3), "rate": round(s.rate, 3), "bias": round(s.bias, 4),
                    "handled": s.handled}
        goal = self._robot.goal
        if goal is not None:
            row["target"] = goal.target
        tof = self.latest_tof
        if tof is not None and tof["t"] != self._last_tof_t:
            self._last_tof_t = tof["t"]
            row["tof"] = {"t": tof["t"], "distance": tof["distance"], "valid": tof["valid"]}
        markers = self.latest_markers
        if markers is not None and markers["t"] != self._last_markers_t:
            self._last_markers_t = markers["t"]
            row["markers"] = markers
        self._rows.append(row)

    async def loop(self) -> None:
        period = 1 / self._cfg.record_rate_hz
        while True:
            self.sample()
            await asyncio.sleep(period)
