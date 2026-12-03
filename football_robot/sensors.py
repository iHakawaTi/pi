"""
HC-SR04 ultrasonic sensor (included in the ME-9455 kit).

Used as a simple safety sensor: while SEARCHING, if something (a wall, a foot)
is closer than `obstacle_cm`, the robot backs off and turns instead of driving
into it.

!! The HC-SR04 ECHO pin outputs 5V. The Pi's GPIO is 3.3V only.
!! Always use a voltage divider on ECHO (see docs/WIRING.md).
"""
from config import UltrasonicConfig


class UltrasonicSensor:
    def __init__(self, cfg: UltrasonicConfig):
        from gpiozero import DistanceSensor  # only available on the Pi
        self.sensor = DistanceSensor(echo=cfg.echo_pin, trigger=cfg.trigger_pin,
                                     max_distance=cfg.max_distance_m)

    def distance_cm(self) -> float | None:
        try:
            return self.sensor.distance * 100.0
        except Exception:
            return None

    def close(self):
        self.sensor.close()


class MockUltrasonic:
    """Always reports a clear path. Change `value` from code to test reactions."""
    def __init__(self, cfg: UltrasonicConfig):
        self.value = cfg.max_distance_m * 100.0

    def distance_cm(self) -> float | None:
        return self.value

    def close(self):
        pass


def make_ultrasonic(cfg: UltrasonicConfig, sim: bool):
    if not cfg.enabled:
        return None
    return MockUltrasonic(cfg) if sim else UltrasonicSensor(cfg)
