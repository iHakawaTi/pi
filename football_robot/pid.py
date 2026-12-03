class PID:
    def __init__(self, kp: float, ki: float = 0.0, kd: float = 0.0, i_limit: float = 1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i_limit = i_limit
        self.reset()

    def reset(self):
        self._integral = 0.0
        self._prev_error = None
        self._prev_time = None

    def update(self, error: float, now: float) -> float:
        dt = 0.0 if self._prev_time is None else max(1e-3, now - self._prev_time)
        if dt:
            self._integral = max(-self.i_limit, min(self.i_limit, self._integral + error * dt))
        deriv = 0.0 if (self._prev_error is None or not dt) else (error - self._prev_error) / dt
        self._prev_error, self._prev_time = error, now
        return self.kp * error + self.ki * self._integral + self.kd * deriv
