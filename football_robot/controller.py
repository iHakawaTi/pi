"""
The robot's "brain": a state machine that turns detections into wheel speeds.

    SEARCH   -> spin in place until the ball is seen
    APPROACH -> drive towards the ball, keeping it centred
    ALIGN    -> orbit around the ball until the target is directly behind it
    SHOOT    -> drive straight through the ball towards the target

How ALIGN works (single forward camera, differential drive):
  The robot is lined up when the ball and the target appear at the same
  horizontal position in the image. If the target appears to the RIGHT of the
  ball, the robot must move LEFT around the ball (parallax makes the near ball
  shift faster than the far target). Driving forward while holding the ball
  off-centre to the right makes the robot curve left around it, i.e. orbit.

This module has no hardware or OpenCV dependencies, so it can be unit tested.
"""
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional

from config import ControlConfig
from pid import PID
from vision.types import Detection


class State(Enum):
    SEARCH = auto()
    APPROACH = auto()
    ALIGN = auto()
    SHOOT = auto()


@dataclass
class Command:
    left: float
    right: float
    state: State
    note: str = ""


def mix(forward: float, steer: float) -> tuple[float, float]:
    """forward/steer (-1..1) -> left/right wheel speeds. Positive steer turns right."""
    left, right = forward + steer, forward - steer
    m = max(1.0, abs(left), abs(right))
    return left / m, right / m


class Controller:
    def __init__(self, cfg: ControlConfig):
        self.cfg = cfg
        self.steer_pid = PID(cfg.steer_kp, cfg.steer_ki, cfg.steer_kd)
        self.state = State.SEARCH
        self.state_since = 0.0
        self.last_ball: Optional[Detection] = None
        self.last_ball_time = -1e9
        self.last_target_time = -1e9
        self.orbit_dir = 1  # +1 = orbit left (ball kept on right), -1 = orbit right

    # ---- helpers -------------------------------------------------------
    def _set_state(self, s: State, now: float):
        if s != self.state:
            self.state = s
            self.state_since = now
            self.steer_pid.reset()

    def _steer_to(self, x: float, setpoint: float, now: float) -> float:
        return max(-1.0, min(1.0, self.steer_pid.update(x - setpoint, now)))

    # ---- main entry point ----------------------------------------------
    def update(self, ball: Optional[Detection], target: Optional[Detection], now: float) -> Command:
        c = self.cfg
        if ball is not None:
            self.last_ball, self.last_ball_time = ball, now
        if target is not None:
            self.last_target_time = now
        ball_lost = (now - self.last_ball_time) > c.ball_lost_timeout_s
        # brief dropouts: keep using the last known ball position
        b = ball if ball is not None else (None if ball_lost else self.last_ball)

        if self.state == State.SEARCH:
            if b is not None:
                self._set_state(State.APPROACH, now)
            else:
                # spin towards the side the ball was last seen on
                direction = 1 if (self.last_ball is None or self.last_ball.x >= 0) else -1
                l, r = mix(0.0, direction * c.search_turn_speed)
                return Command(l, r, self.state, "looking for ball")

        if self.state == State.APPROACH:
            if b is None:
                self._set_state(State.SEARCH, now)
                return self.update(None, target, now)
            if b.distance_m is not None and b.distance_m < c.near_distance_m:
                self._set_state(State.ALIGN, now)
            else:
                steer = self._steer_to(b.x, 0.0, now)
                fwd = c.approach_speed * max(0.3, 1 - abs(b.x))  # slow down while turning
                l, r = mix(fwd, steer)
                return Command(l, r, self.state, f"ball {b.distance_m or 0:.2f}m")

        if self.state == State.ALIGN:
            if b is None:
                self._set_state(State.SEARCH, now)
                return self.update(None, target, now)
            if b.distance_m is not None and b.distance_m > c.near_distance_m * 1.5:
                self._set_state(State.APPROACH, now)
                return self.update(ball, target, now)

            if target is not None:
                err = target.x - b.x
                self.orbit_dir = 1 if err > 0 else -1
                if abs(err) < c.align_tolerance:
                    if abs(b.x) < c.centered_tolerance:
                        self._set_state(State.SHOOT, now)
                        return self.update(ball, target, now)
                    # lined up but not centred: rotate in place to centre
                    l, r = mix(0.0, self._steer_to(b.x, 0.0, now) * 0.6)
                    return Command(l, r, self.state, "lined up, centring")
                note = f"orbit {'L' if self.orbit_dir > 0 else 'R'} err={err:+.2f}"
            else:
                # target not visible: keep orbiting in the last useful direction
                waited = now - max(self.state_since, self.last_target_time)
                if waited > c.target_search_timeout_s:
                    self._set_state(State.SHOOT, now)  # give up and just push
                    return self.update(ball, target, now)
                note = f"orbit, no target ({waited:.1f}s)"

            setpoint = self.orbit_dir * c.orbit_ball_offset
            steer = self._steer_to(b.x, setpoint, now)
            fwd = c.orbit_speed
            if b.distance_m is not None and b.distance_m < c.too_close_m:
                fwd = -c.orbit_speed * 0.5  # back off a little
            l, r = mix(fwd, steer)
            return Command(l, r, self.state, note)

        if self.state == State.SHOOT:
            if now - self.state_since > c.shoot_duration_s:
                self._set_state(State.SEARCH if b is None else State.APPROACH, now)
                return self.update(ball, target, now)
            steer = self._steer_to(b.x, 0.0, now) * 0.5 if b is not None else 0.0
            l, r = mix(c.shoot_speed, steer)
            return Command(l, r, self.state, "SHOOT!")

        return Command(0.0, 0.0, self.state, "idle")
