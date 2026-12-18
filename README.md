# PyRobot
Raspberry on wheels: a Pimoroni Trilobot (Raspberry Pi 4) driven from a web page.

- [links to datasheets](./datasheets.md)
- v1 (2022 experiments: pigpio, sonar, IMU, ArUco) is on the `main` branch history.

## Hardware

| Part | Interface |
|---|---|
| 2 DC motors (no encoders), DRV8833 H-bridge | GPIO 26 (enable), 8, 9, 10, 11 |
| Rear plastic skid, slides on the floor (keeps the robot level) | |
| VL53L5CX 8x8 time-of-flight, ~11 cm above the floor | I2C `0x29` |
| Camera Module v2 NoIR (IMX219) | CSI |
| MPU6050 IMU | I2C `0x68` |
| SN3218 underlighting LEDs | I2C `0x54` |
| HC-SR04 sonar | GPIO 13 (trig), 25 (echo) |

## Control page

http://bird.local:8000

- Live camera (800x600, 20 fps, hardware JPEG, NoIR tuning).
- Distance overlay from the time-of-flight sensor, smoothed over time:
  heatmap (only near things coloured, nearest obstacle labelled),
  numbers in cm, or off.
- Drive with `W A S D`, `Z Q S D`, the arrow keys, `I J K L`, or the on-screen
  pad; power slider (keep it low on a short cable).

The ToF grid is placed on the image from the datasheet fields of view
(`tof_fov_in_camera`), centred, without a measured calibration: good to
about one zone (~5.6°). Its two bottom rows see the floor; the floor
distances in `tof_floor_mm` (measured on a flat floor) keep it from being
shown as an obstacle. Re-measure them if the sensor mounting changes.

## Layout

```
pyrobot/
  config.py          pins and constants
  robot.py           drive mixing, goals, safety stop (watchdog)
  control.py         closed-loop goals (turn in place)
  recorder.py        50 Hz run logs (JSONL in ~/pyrobot-logs on the robot)
  server.py          FastAPI app: page, WebSocket /ws (protocol in docstring)
  hardware/          motors (lgpio), camera (picamera2), tof, imu, sim
  web/               the control page (plain JS, no build step)
deploy/pyrobot.service
scripts/deploy.sh    rsync to the robot + restart the service
```

## Turning (closed loop)

The page's turn buttons (and `{"type": "turn", "angle": deg}` on the
WebSocket) turn in place to a heading measured by the gyro
(`pyrobot/control.py`): full power far from the target, proportional within
~10°, brake within 0.5°, done once still within 1.5°. The skid and a
dragging cable add friction, so the minimum push (0.25) is above the
measured dead zone (~0.20). Measured: 90° in ~1.4 s, 10° in ~0.5 s, final
error under 0.5°.

## Run

On a laptop, with simulated hardware:

```
uv sync --extra sim
uv run python -m pyrobot.server --sim      # http://localhost:8000
uv run pytest
```

On the robot: `scripts/deploy.sh`, then open http://bird.local:8000.
Logs: `ssh bird@bird.local journalctl -u pyrobot -f`.

### Robot setup (already done on `bird`)

```
sudo raspi-config nonint do_i2c 0
echo dtparam=i2c_arm_baudrate=1000000 | sudo tee -a /boot/firmware/config.txt
sudo apt install --no-install-recommends python3-picamera2 python3-fastapi \
    python3-uvicorn python3-websockets python3-lgpio python3-numpy i2c-tools rsync
python3 -m venv --system-site-packages ~/venv
~/venv/bin/pip install vl53l5cx-ctypes
```

## Safety
The browser repeats drive commands every 100 ms; the robot stops if none
arrives for 300 ms, when the page loses focus, or when the connection drops.
