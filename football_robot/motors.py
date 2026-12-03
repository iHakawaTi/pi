"""
Differential-drive motor control with one interface:

    motors.drive(left, right)   # each -1.0 (full reverse) .. +1.0 (full forward)
    motors.stop()
    motors.close()

- L298NMotors: real hardware via gpiozero (works on Pi 5 with the lgpio backend)
- MockMotors:  prints/stores commands so you can test on a laptop
"""
import time

from config import MotorConfig


def _shape(v: float, cfg: MotorConfig, invert: bool) -> float:
    """Clamp, apply deadband compensation and direction inversion."""
    v = max(-1.0, min(1.0, v)) * cfg.max_speed
    if abs(v) < 0.02:
        return 0.0
    # map (0..1] -> [min_effective..1] so small commands still move the wheels
    sign = 1 if v > 0 else -1
    v = sign * (cfg.min_effective + (1 - cfg.min_effective) * abs(v))
    return -v if invert else v


class L298NMotors:
    def __init__(self, cfg: MotorConfig):
        from gpiozero import Motor  # only available on the Pi
        self.cfg = cfg
        self.left = Motor(forward=cfg.left_in1, backward=cfg.left_in2, enable=cfg.left_en, pwm=True)
        self.right = Motor(forward=cfg.right_in1, backward=cfg.right_in2, enable=cfg.right_en, pwm=True)
        self.last = (0.0, 0.0)

    def drive(self, left: float, right: float):
        self.left.value = _shape(left, self.cfg, self.cfg.invert_left)
        self.right.value = _shape(right, self.cfg, self.cfg.invert_right)
        self.last = (left, right)

    def stop(self):
        self.left.stop()
        self.right.stop()
        self.last = (0.0, 0.0)

    def close(self):
        self.stop()
        self.left.close()
        self.right.close()


class MockMotors:
    def __init__(self, cfg: MotorConfig, verbose: bool = False):
        self.cfg = cfg
        self.verbose = verbose
        self.last = (0.0, 0.0)
        self._last_print = 0.0

    def drive(self, left: float, right: float):
        self.last = (max(-1, min(1, left)), max(-1, min(1, right)))
        if self.verbose and time.monotonic() - self._last_print > 0.5:
            print(f"[MOTORS] L={self.last[0]:+.2f}  R={self.last[1]:+.2f}")
            self._last_print = time.monotonic()

    def stop(self):
        self.drive(0.0, 0.0)

    def close(self):
        self.stop()


def make_motors(cfg: MotorConfig, sim: bool, verbose: bool = False):
    return MockMotors(cfg, verbose) if sim else L298NMotors(cfg)
