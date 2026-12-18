# PyRobot
Raspberry on wheels: a Pimoroni Trilobot (Raspberry Pi 4) driven from a web page.

- [links to datasheets](./datasheets.md)
- v1 (2022 experiments: pigpio, sonar, IMU, ArUco) is on the `main` branch history.

## Hardware

| Part | Interface |
|---|---|
| 2 DC motors, DRV8833 H-bridge | GPIO 26 (enable), 8, 9, 10, 11 |
| VL53L5CX 8x8 time-of-flight | I2C `0x29` |
| Camera Module v2 (IMX219) | CSI |
| MPU6050 IMU | I2C `0x68` |
| SN3218 underlighting LEDs | I2C `0x54` |
| HC-SR04 sonar | GPIO 13 (trig), 25 (echo) |

## Layout

```
pyrobot/
  config.py          pins and constants
  robot.py           drive mixing + safety stop (watchdog)
  server.py          FastAPI app: page, WebSocket /ws (protocol in docstring)
  hardware/          motors (lgpio), camera (picamera2), tof, sim
  web/               the control page (plain JS, no build step)
deploy/pyrobot.service
scripts/deploy.sh    rsync to the robot + restart the service
```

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
