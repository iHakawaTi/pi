"""Sanity tests that run without any hardware or camera:  python -m pytest -q"""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from config import Config  # noqa: E402
from controller import Controller, State  # noqa: E402
from vision.ball_detector import HSVBallDetector  # noqa: E402
from vision.target_detector import ArucoTargetDetector  # noqa: E402
from vision.types import Detection  # noqa: E402


def synthetic_frame(ball_x=400, marker_x=150):
    cfg = Config()
    img = np.full((cfg.camera.height, cfg.camera.width, 3), 60, np.uint8)
    cv2.circle(img, (ball_x, 330), 30, (0, 128, 255), -1)  # orange ball (BGR)
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg.target.aruco_dict))
    m = cv2.aruco.generateImageMarker(d, cfg.target.marker_id, 100)
    m = cv2.copyMakeBorder(m, 20, 20, 20, 20, cv2.BORDER_CONSTANT, value=255)
    img[60:200, marker_x - 70:marker_x + 70] = cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)
    return cfg, img


def test_ball_detected():
    cfg, img = synthetic_frame()
    ball = HSVBallDetector(cfg.ball, cfg.camera).detect(img)
    assert ball is not None
    assert abs(ball.cx - 400) < 3 and ball.x > 0
    assert ball.distance_m is not None


def test_target_detected():
    cfg, img = synthetic_frame()
    t = ArucoTargetDetector(cfg.target, cfg.camera).detect(img)
    assert t is not None and t.x < 0


def det(x, dist):
    return Detection(x, 0.3, 0, 0, 20, dist)


def test_state_flow():
    cfg = Config().control
    c = Controller(cfg)
    t = 0.0
    assert c.update(None, None, t).state == State.SEARCH
    t += 0.05
    cmd = c.update(det(0.5, 1.0), None, t)          # far ball on the right
    assert cmd.state == State.APPROACH and cmd.left > cmd.right  # turning right
    t += 0.05
    cmd = c.update(det(0.0, 0.25), det(0.5, 2.0), t)  # close; target right of ball
    assert cmd.state == State.ALIGN and c.orbit_dir == 1
    t += 0.05
    cmd = c.update(det(0.0, 0.25), det(0.02, 2.0), t)  # lined up + centred
    assert cmd.state == State.SHOOT and cmd.left > 0.5 and cmd.right > 0.5
    t += cfg.shoot_duration_s + 0.1
    assert c.update(None, None, t).state in (State.SEARCH, State.APPROACH)


def test_lost_ball_returns_to_search():
    cfg = Config().control
    c = Controller(cfg)
    c.update(det(0.0, 1.0), None, 0.0)
    c.update(det(0.0, 1.0), None, 0.05)
    assert c.update(None, None, 0.05 + cfg.ball_lost_timeout_s + 0.1).state == State.SEARCH
