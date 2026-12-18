"""Robot configuration: pin mapping and tunable constants."""

from dataclasses import dataclass


@dataclass(frozen=True)
class WheelPins:
    """DRV8833 inputs of one wheel.

    Driving forward holds `forward_high` high and PWMs `forward_pwm`
    (slow decay); reverse swaps the two pins.
    """

    forward_high: int
    forward_pwm: int


@dataclass
class Config:
    # --- Motors (DRV8833 dual H-bridge), BCM numbering, mapping from v1.
    motor_enable_pin: int = 26
    left_wheel: WheelPins = WheelPins(forward_high=11, forward_pwm=8)
    right_wheel: WheelPins = WheelPins(forward_high=10, forward_pwm=9)
    pwm_frequency_hz: int = 200
    max_power: float = 0.8  # cap on wheel power, 0..1
    command_timeout_s: float = 0.3  # motors stop if no command for this long

    # --- Camera (IMX219). The 1640x1232 sensor mode has the full field of
    # view, so the v1 full-resolution calibration still applies (scaled).
    camera_size: tuple[int, int] = (800, 600)
    camera_sensor_size: tuple[int, int] = (1640, 1232)
    camera_fps: int = 20
    # NoIR module (no infrared filter): its tuning fixes the magenta cast.
    camera_tuning: str | None = "imx219_noir.json"
    # Intrinsics for the 800x600 stream (scripts/camera/calibrate_charuco.py).
    camera_calibration: str = "config/camera_calibration.json"

    # --- ArUco markers for movement calibration (scripts/camera/make_boards.py),
    # DICT_4X4_50 ids 8 and 19. Printed at ~97 %: black square measured 97 mm.
    marker_size_m: float = 0.097

    # --- IMU (MPU6050, I2C 0x68), used for the heading.
    imu_rate_hz: int = 200
    imu_calibration_s: float = 1.0  # robot must be still at start-up

    # --- Closed-loop goals (turn by angle...).
    control_rate_hz: int = 50

    # --- Run recorder (logs for tuning and checking the control loops).
    record_rate_hz: int = 50
    record_dir: str = "~/pyrobot-logs"

    # --- Time-of-flight (VL53L5CX, 8x8 zones, I2C 0x29).
    tof_frequency_hz: int = 15
    # Part of the camera image covered by the ToF field of view: measured
    # 44.2 deg field (bottle sweep, scratch test) in the calibrated camera
    # (64.8 x 50.9 deg): tan(22.1°) / tan(32.4°), tan(22.1°) / tan(25.45°).
    tof_fov_in_camera: tuple[float, float] = (0.640, 0.854)
    # The sensor sits ~11 cm above the ground, so its lowest rows see the
    # floor. Floor distance per row (0 = sees no floor), measured on a flat
    # floor; a reading at >= 85% of it is floor, not an obstacle.
    # Re-measured after raising the rear skid (robot ~level, IMU tilt 3 deg):
    # rows 6-7 reach the floor; on the shiny laminate they are often invalid
    # or see past it (the beam glances off).
    tof_floor_mm: tuple[int, ...] = (0, 0, 0, 0, 0, 0, 380, 270)
    # Measured by turning past a bottle: field of view 44.2 deg (datasheet
    # 45), centre 0.6 deg right of the camera's (CCW positive: -0.6).
    tof_hfov_deg: float = 44.2
    tof_yaw_deg: float = -0.6

    # --- Map (occupancy grid from ToF scans, see mapping.py).
    map_cell_m: float = 0.025
    map_size_cells: int = 320  # 8 m x 8 m, robot starts in the middle
    # ToF rows used for obstacles: near the horizon. Rows 6-7 see the floor
    # (or, on a shiny floor, nothing); row 0-1 mostly see high up.
    map_rows: tuple[int, ...] = (2, 3, 4, 5)
    map_max_range_m: float = 2.0  # farther readings are too coarse to map
    # ToF position ahead of the wheel axis (the spin centre). From photos:
    # the sensor bracket is almost above the axle. To measure.
    tof_offset_m: float = 0.02
    camera_offset_m: float = 0.02  # same bracket, just below the ToF
    # Scan: stops relative to the start heading (degrees, CCW positive).
    # On the cable: half a turn. On battery: 0, 30, ..., 330.
    scan_offsets_deg: tuple[float, ...] = (-90, -60, -30, 0, 30, 60, 90)
