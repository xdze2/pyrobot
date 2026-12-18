"""Wheel motors through the DRV8833 H-bridge, using lgpio."""

import lgpio

from pyrobot.config import Config, WheelPins


class Motors:
    def __init__(self, cfg: Config, enable: bool = True):
        self._cfg = cfg
        self._h = lgpio.gpiochip_open(0)
        self._wheel_pins = [
            cfg.left_wheel.forward_high,
            cfg.left_wheel.forward_pwm,
            cfg.right_wheel.forward_high,
            cfg.right_wheel.forward_pwm,
        ]
        for pin in (cfg.motor_enable_pin, *self._wheel_pins):
            lgpio.gpio_claim_output(self._h, pin, 0)
        self._duty: dict[int, float | None] = {pin: None for pin in self._wheel_pins}
        # enable=False lets the pin logic run without the wheels moving.
        lgpio.gpio_write(self._h, cfg.motor_enable_pin, 1 if enable else 0)

    def set(self, left: float, right: float) -> None:
        """Wheel power in -1..1 (positive = forward). 0 brakes."""
        self._wheel(self._cfg.left_wheel, left)
        self._wheel(self._cfg.right_wheel, right)

    def stop(self) -> None:
        self.set(0.0, 0.0)

    def close(self) -> None:
        """Coast, disable the driver and release the pins."""
        for pin in self._wheel_pins:
            self._output(pin, 0)
        lgpio.gpio_write(self._h, self._cfg.motor_enable_pin, 0)
        lgpio.gpiochip_close(self._h)

    def _wheel(self, pins: WheelPins, power: float) -> None:
        # Slow decay: one input held high, the other PWMed. While the PWM
        # pin is low the motor is driven, while it is high it brakes.
        if power >= 0:
            high, pwm = pins.forward_high, pins.forward_pwm
        else:
            high, pwm = pins.forward_pwm, pins.forward_high
        self._output(high, 100)
        self._output(pwm, 100 * (1 - min(1.0, abs(power))))

    def _output(self, pin: int, duty: float) -> None:
        duty = round(duty, 1)
        if self._duty[pin] == duty:
            return  # restarting the PWM on every command would glitch
        self._duty[pin] = duty
        # lgpio holds the pin steadily low at 0% and high at 100%.
        lgpio.tx_pwm(self._h, pin, self._cfg.pwm_frequency_hz, duty)
