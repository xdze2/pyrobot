# PyRobot
Raspberry on wheels: a Pimoroni Trilobot (Raspberry Pi 4) driven from a web page.

- [links to datasheets](./datasheets.md)
- v1 (2022 experiments: pigpio, sonar, IMU, ArUco) is on the `main` branch history.

## Hardware

| Part | Interface |
|---|---|
| 2 DC motors (no encoders), DRV8833 H-bridge, wheels 12 cm apart | GPIO 26 (enable), 8, 9, 10, 11 |
| Rear plastic skid, slides on the floor (keeps the robot level) | |
| VL53L5CX 8x8 time-of-flight, 8.5 cm above the floor, almost above the wheel axle | I2C `0x29` |
| Camera Module v2 NoIR (IMX219) | CSI |
| MPU6050 IMU | I2C `0x68` |
| SN3218 underlighting LEDs | I2C `0x54` |
| HC-SR04 sonar | GPIO 13 (trig), 25 (echo) |

## Control page

http://robot.local:8000

![Control page: camera with the distance overlay, the map, the controls](docs/control-page.png)

- Live camera (800x600, 20 fps, hardware JPEG, NoIR tuning), with the
  time-of-flight distances on top (heatmap, nearest obstacle labelled, or
  numbers in cm) and ArUco markers outlined with their id and distance.
- The map (below), the robot drawn to scale on it.
- Drive with `W A S D`, `Z Q S D`, the arrow keys, `I J K L`, or the on-screen
  pad; turn buttons (90°, 180°, gyro closed loop); power slider.

<img src="docs/camera-overlay.png" alt="Camera view: ToF heatmap and a marker" width="480">

The ToF field (44.2°) and its direction (0.6° right of the camera) were
measured by turning past a bottle and comparing the ToF columns with the
calibrated camera; the overlay is placed from those numbers.

## Map

<img src="docs/map.png" alt="Map: free, obstacles, covered areas, markers" width="420">

A top-down occupancy grid (2.5 cm cells, `pyrobot/mapping.py`):

- **scan** turns to 7 stops (−90° … +90° on the cable; a full turn on
  battery) and takes the median of 3 ToF frames at each;
- each ToF zone's hit is placed in 3D (sensor height and tilt): floor (free
  up to it), obstacle (up to the robot's 14 cm), or **covered** (higher: the
  robot fits under, e.g. a bed); free space only counts where the beam stays
  within the robot's height;
- the robot's position comes from the gyro and the wheel powers (speed
  model, ±6 %), also when driving by hand; each scan is matched against the
  map to correct it, and single frames keep adding to the map while driving;
- markers (`scripts/camera/make_boards.py`, landmarks 24 32 5 9 45 46) seen
  while the robot stands still are placed on the map.

The map is saved on the robot (`~/pyrobot-maps/map.npz`) and loaded at
start-up; an unreadable file is set aside as `map.npz.bad`. Known issue:
some tall walls also show as covered when only the sensor's top rows get
an echo.

## Graph SLAM

The purple graph on the map: the robot's stops and the markers, placed by
weighted least squares (`pyrobot/slam.py`), with their 95 % ellipses. Each
pause of about 1 s adds a stop. It gives the robot its position: the latest
stop, plus dead reckoning since. A scan matched to the map is one more
measurement. When the measurements disagree (cost/dof above 3), it is not used.

It starts over when the robot is lifted or restarted: one saved marker finds
the robot roughly, then all of them enter the new graph as priors.

Checked with a tape on two recorded drives: marker distances of 95 and
177 cm came out within 1.5 cm. Every distance scales with the size of the
printed markers: measure the black square (`marker_size_m` in `config.py`).

```
uv run --with matplotlib python scripts/slam_demo.py              # simulated
uv run python scripts/record.py NAME                              # record a drive
uv run --with matplotlib python scripts/slam_demo.py --log FILE   # solve it
```

## Layout

```
pyrobot/
  config.py          pins and constants
  robot.py           drive mixing, goals, safety stop (watchdog)
  control.py         closed-loop goals: turn, straight (heading hold), scan
  mapping.py         occupancy grid, scan matching, landmarks
  slam.py            graph SLAM: solvers and simulator
  slam_log.py        a drive -> stops, moves and sightings
  slam_live.py       the graph solved while driving: the robot's position
  recorder.py        50 Hz run logs (JSONL in ~/pyrobot-logs on the robot)
  server.py          FastAPI app: page, WebSocket /ws (protocol in docstring)
  hardware/          motors (lgpio), camera (picamera2), tof, imu, sim
  vision/markers.py  ArUco marker poses (camera calibration)
  web/               the control page (plain JS, no build step)
config/camera_calibration.json   camera intrinsics (ChArUco, 0.31 px)
deploy/pyrobot.service
scripts/deploy.sh    rsync to the robot + restart the service
scripts/camera/      printable boards and markers, calibration capture + fit
scripts/motion_check.py   measure turns / drives against a marker
docs/                screenshots
```

## Turning (closed loop)

The page's turn buttons (and `{"type": "turn", "angle": deg}` on the
WebSocket) turn in place to a heading measured by the gyro
(`pyrobot/control.py`): full power far from the target, proportional within
~10°, brake within 0.5°, done once still within 1.5°. The skid and a
dragging cable add friction, so the minimum push (0.25) is above the
measured dead zone (~0.20). Measured: 90° in ~1.4 s, 10° in ~0.5 s, final
error under 0.5°.

## Driving straight

`{"type": "straight", "distance": m}` (and the map's 20 cm buttons) holds
the heading with a gyro PID while driving; open loop, the robot curves
~9°/s. No encoders: the distance comes from a speed model measured against
a marker (dead zone 0.20, then 0.24 m/s per unit of power); 10 cm drives
came out at 95-110 mm, heading within 0.6°.

## Run

On a laptop, with simulated hardware:

```
uv sync --extra sim
uv run python -m pyrobot.server --sim      # http://localhost:8000
uv run pytest
```

On the robot: `scripts/deploy.sh`, then open http://robot.local:8000.
Logs: `ssh robot@robot.local journalctl -u pyrobot -f`.

### Robot setup (already done on `robot`)

```
sudo raspi-config nonint do_i2c 0
echo dtparam=i2c_arm_baudrate=1000000 | sudo tee -a /boot/firmware/config.txt
sudo apt install --no-install-recommends python3-picamera2 python3-fastapi \
    python3-uvicorn python3-websockets python3-lgpio python3-numpy \
    i2c-tools rsync
python3 -m venv --system-site-packages ~/venv
# OpenCV from pip: python3-opencv (apt) takes 600 MB more.
~/venv/bin/pip install --no-cache-dir 'opencv-python-headless<5' vl53l5cx-ctypes
```

## Safety
The browser repeats drive commands every 100 ms; the robot stops if none
arrives for 300 ms, when the page loses focus, or when the connection drops.

Turns, scans and routes stop when the page that started them is silent for
1 s (connection lost, page hidden or closed), when the gyro stops answering,
or on any error in the control loop. Routes also stop without ToF frames.

Lifting the robot makes its position on the map unknown: show it a known
marker, or press scan near the place it was lifted from.
