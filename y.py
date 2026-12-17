"""
Football robot -- everything in one file, hardware via GPIO Zero.

RUN THE ROBOT
    python3 football_robot.py --start-paused   # window opens, motors off until you press P
    python3 football_robot.py                  # motors on immediately
    python3 football_robot.py --chase          # simple mode: find the ball and push it (no marker needed)
    python3 football_robot.py --no-display     # over SSH

CHECK THINGS FIRST (do these in order when something is wrong)
    python3 football_robot.py --check-vision   # camera only, NO motors: is the ball detected?
    python3 football_robot.py --test-motors    # wheels lifted: does each wheel spin the right way?
    python3 football_robot.py --test-steer     # robot only TURNS to face the ball (no driving)

OTHER
    python3 football_robot.py --sim            # laptop: webcam + fake motors
    python3 football_robot.py --detector yolo  # use YOLO instead of colour (pip install ultralytics)
    python3 football_robot.py --make-marker    # writes marker_0_A4.png

Keys in the window:
    Q quit   P pause/resume motors   M show colour mask
    C  CALIBRATE: hold the ball in the green box in the middle and press C.
       The robot learns the ball's colour from the camera and prints the
       HSV values -- paste them into the settings below to keep them.

States:
    SEARCH   -> turn a little, stop and look, repeat, until the ball is seen
    APPROACH -> drive to the ball, keeping it centred
    ALIGN    -> circle the ball until the target marker is behind it
                (if no marker is seen within a few seconds -> just push)
    SHOOT    -> drive straight through the ball, then search again
"""
import argparse
import math
import time
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional

import cv2
import numpy as np

# =====================================================================
# 1. SETTINGS (edit these, not the code below)
# =====================================================================
# Camera
CAM_WIDTH, CAM_HEIGHT, CAM_FPS = 640, 480, 30
WEBCAM_INDEX = 0            # used in --sim
HFOV_DEG = 54.0             # Pi Camera Rev 1.3 (v1) ~54
FLIP_180 = False            # camera mounted upside down?
CAMERA_OFFSET_M = 0.0       # camera distance RIGHT of the robot's centre (left = negative).
                            # Leave 0 unless the camera is clearly off-centre.

# Ball colour (HSV). Easiest: press C in the window with the ball in the green box.
HSV_LOWER = (17, 120, 50)   # yellow ball
HSV_UPPER = (32, 255, 255)
MIN_RADIUS_PX = 8           # ignore blobs smaller than this
MIN_FILL = 0.45             # blob area / circle area: 1.0 = perfect disc. Works even when
                            # the ball is cut off at the edge of the picture.
BALL_DIAMETER_M = 0.159

# YOLO (only with --detector yolo)
YOLO_MODEL = "yolo11n.pt"   # for speed on the Pi: yolo export model=yolo11n.pt format=ncnn imgsz=320
YOLO_CONF = 0.30
YOLO_IMGSZ = 320

# Target (printed ArUco marker)
ARUCO_DICT = "DICT_4X4_50"
MARKER_ID = 0               # -1 = any id
MARKER_SIZE_M = 0.18

# Motors: L298N, BCM pin numbers. Run --test-motors to check these!
LEFT_FORWARD, LEFT_BACKWARD, LEFT_ENABLE = 20, 21, 13
RIGHT_FORWARD, RIGHT_BACKWARD, RIGHT_ENABLE = 5, 6, 12
INVERT_LEFT = True
INVERT_RIGHT = False
MAX_SPEED = 1.0
MIN_EFFECTIVE = 0.4         # PWM below this stalls the TT motors

# Ultrasonic HC-SR04 (ECHO through the voltage divider!)
ULTRASONIC_ENABLED = True
TRIGGER_PIN, ECHO_PIN = 23, 24
ULTRASONIC_MAX_M = 2.0
OBSTACLE_CM = 15.0

# Control
LOOP_HZ = 30.0
STEER_KP, STEER_KI, STEER_KD = 0.35, 0.0, 0.05
SEARCH_TURN_SPEED = 0.10
SEARCH_TURN_S = 0.15        # search: turn this long...
SEARCH_LOOK_S = 0.45        # ...then stand still this long to look
APPROACH_SPEED = 0.30
NEAR_DISTANCE_M = 0.35      # closer than this -> start aligning (or push in --chase)
ORBIT_SPEED = 0.25
ORBIT_BALL_OFFSET = 0.30
TOO_CLOSE_M = 0.18
ALIGN_TOLERANCE = 0.08
CENTERED_TOLERANCE = 0.15
ALIGN_NO_TARGET_S = 3.0     # no marker seen for this long while aligning -> just push
SHOOT_SPEED = 0.90
SHOOT_DURATION_S = 1.0
BALL_LOST_TIMEOUT_S = 0.8


# =====================================================================
# 2. HARDWARE (GPIO Zero)
# =====================================================================
def setup_gpio(sim: bool):
    if sim:
        from gpiozero import Device
        from gpiozero.pins.mock import MockFactory, MockPWMPin
        Device.pin_factory = MockFactory(pin_class=MockPWMPin)


def make_robot():
    from gpiozero import Motor, Robot
    left = Motor(forward=LEFT_FORWARD, backward=LEFT_BACKWARD, enable=LEFT_ENABLE, pwm=True)
    right = Motor(forward=RIGHT_FORWARD, backward=RIGHT_BACKWARD, enable=RIGHT_ENABLE, pwm=True)
    return Robot(left=left, right=right)


def shape_speed(v: float, invert: bool) -> float:
    """Clamp, apply MAX_SPEED, lift small values above the stall zone, invert."""
    v = max(-1.0, min(1.0, v)) * MAX_SPEED
    if abs(v) < 0.02:
        return 0.0
    sign = 1 if v > 0 else -1
    v = sign * (MIN_EFFECTIVE + (1 - MIN_EFFECTIVE) * abs(v))
    return -v if invert else v


def drive(robot, left: float, right: float):
    robot.value = (shape_speed(left, INVERT_LEFT), shape_speed(right, INVERT_RIGHT))


def make_ultrasonic(sim: bool):
    if not ULTRASONIC_ENABLED or sim:
        return None
    try:
        from gpiozero import DistanceSensor
        return DistanceSensor(echo=ECHO_PIN, trigger=TRIGGER_PIN, max_distance=ULTRASONIC_MAX_M)
    except Exception as e:  # noqa: BLE001
        print(f"[WARN] Ultrasonic sensor not available ({e}) -- continuing without it")
        return None


# =====================================================================
# 3. CAMERA
# =====================================================================
class PiCamera:
    def __init__(self):
        from picamera2 import Picamera2
        self.cam = Picamera2()
        # "RGB888" in Picamera2 is BGR byte order -> works directly with OpenCV
        conf = self.cam.create_video_configuration(
            main={"size": (CAM_WIDTH, CAM_HEIGHT), "format": "RGB888"},
            controls={"FrameRate": CAM_FPS})
        self.cam.configure(conf)
        self.cam.start()
        time.sleep(1.0)  # let exposure / white balance settle

    def read(self):
        frame = self.cam.capture_array()
        if frame.ndim == 3 and frame.shape[2] == 4:  # some configs return BGRA
            frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
        return cv2.rotate(frame, cv2.ROTATE_180) if FLIP_180 else frame

    def release(self):
        self.cam.stop()


class OpenCVCamera:
    def __init__(self, source=None):
        self.is_file = isinstance(source, str)
        self.cap = cv2.VideoCapture(source if source is not None else WEBCAM_INDEX)
        if not self.cap.isOpened():
            raise RuntimeError(f"Could not open camera/video: {source or WEBCAM_INDEX}")
        if not self.is_file:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAM_WIDTH)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAM_HEIGHT)

    def read(self):
        ok, frame = self.cap.read()
        if not ok and self.is_file:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, frame = self.cap.read()
        if not ok:
            return None
        frame = cv2.resize(frame, (CAM_WIDTH, CAM_HEIGHT))
        return cv2.rotate(frame, cv2.ROTATE_180) if FLIP_180 else frame

    def release(self):
        self.cap.release()


def open_camera(sim: bool, video: Optional[str] = None):
    if video:
        return OpenCVCamera(video)
    return OpenCVCamera() if sim else PiCamera()


# =====================================================================
# 4. VISION
# =====================================================================
@dataclass
class Detection:
    x: float                     # -1 (left) .. +1 (right), relative to the ROBOT's centre
    y: float
    cx: int                      # centre in pixels (for drawing)
    cy: int
    size_px: float               # ball radius / marker side in pixels
    distance_m: Optional[float]


def focal_length_px(frame_width: int) -> float:
    return (frame_width / 2) / math.tan(math.radians(HFOV_DEG) / 2)


def normalize(cx, cy, w, h):
    return (cx - w / 2) / (w / 2), (cy - h / 2) / (h / 2)


def centre_x(x, dist):
    """Correct x for a camera that is not in the middle of the robot (small, capped)."""
    if not dist or CAMERA_OFFSET_M == 0 or dist < 0.15:
        return x
    shift = CAMERA_OFFSET_M / (dist * math.tan(math.radians(HFOV_DEG) / 2))
    return x + max(-0.2, min(0.2, shift))


def hsv_mask(hsv, lower, upper):
    lo, hi = np.array(lower), np.array(upper)
    if lo[0] <= hi[0]:
        return cv2.inRange(hsv, lo, hi)
    return cv2.inRange(hsv, lo, np.array([179, hi[1], hi[2]])) | \
        cv2.inRange(hsv, np.array([0, lo[1], lo[2]]), hi)


def calibrate_from_patch(frame, half=30):
    """Learn the ball's HSV range from the square in the middle of the frame."""
    h, w = frame.shape[:2]
    patch = frame[h // 2 - half:h // 2 + half, w // 2 - half:w // 2 + half]
    hsv = cv2.cvtColor(cv2.GaussianBlur(patch, (7, 7), 0), cv2.COLOR_BGR2HSV).reshape(-1, 3)
    hsv = hsv[hsv[:, 1] > 60]            # drop white stripes / glare (low saturation)
    if len(hsv) < 200:
        return None
    hue = hsv[:, 0].astype(int)
    # handle red (hue wraps around 0/180)
    if np.percentile(hue, 95) - np.percentile(hue, 5) > 90:
        hue = np.where(hue < 90, hue + 180, hue)
    h_lo, h_hi = np.percentile(hue, 3) - 6, np.percentile(hue, 97) + 6
    s_lo = max(50, np.percentile(hsv[:, 1], 3) - 40)
    v_lo = max(30, np.percentile(hsv[:, 2], 3) - 50)
    lower = (int(h_lo) % 180, int(s_lo), int(v_lo))
    upper = (int(h_hi) % 180 if h_hi >= 180 else int(min(179, h_hi)), 255, 255)
    return lower, upper


class BallDetector:
    """Largest round blob of the ball's colour (robust to stripes, glare and the
    ball being cut off at the edge of the picture)."""

    def __init__(self):
        self.lower, self.upper = HSV_LOWER, HSV_UPPER
        self.kernel = np.ones((5, 5), np.uint8)
        self.close_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (21, 21))
        self.last_mask = None
        self.why = ""            # reason shown on screen when nothing is found

    def detect(self, frame) -> Optional[Detection]:
        h, w = frame.shape[:2]
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (7, 7), 0), cv2.COLOR_BGR2HSV)
        mask = hsv_mask(hsv, self.lower, self.upper)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.close_kernel)
        self.last_mask = mask

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            self.why = "no ball-coloured pixels (press C to calibrate)"
            return None
        best, best_area = None, 0.0
        for c in contours:
            area = cv2.contourArea(c)
            (_, _), r = cv2.minEnclosingCircle(c)
            if r < MIN_RADIUS_PX:
                continue
            fill = area / (math.pi * r * r)
            if fill >= MIN_FILL and area > best_area:
                best, best_area = c, area
        if best is None:
            self.why = "coloured blobs found but none round/big enough"
            return None

        (cx, cy), r = cv2.minEnclosingCircle(best)
        dist = focal_length_px(w) * BALL_DIAMETER_M / (2 * r) if r > 0 else None
        nx, ny = normalize(cx, cy, w, h)
        self.why = ""
        return Detection(centre_x(nx, dist), ny, int(cx), int(cy), r, dist)


class YoloBallDetector:
    """COCO class 32 = 'sports ball'. Heavier, but ignores colour/lighting."""

    def __init__(self):
        from ultralytics import YOLO
        self.model = YOLO(YOLO_MODEL)
        self.last_mask = None
        self.lower, self.upper = HSV_LOWER, HSV_UPPER
        self.why = ""

    def detect(self, frame) -> Optional[Detection]:
        h, w = frame.shape[:2]
        res = self.model.predict(frame, imgsz=YOLO_IMGSZ, conf=YOLO_CONF, classes=[32], verbose=False)[0]
        if res.boxes is None or len(res.boxes) == 0:
            self.why = "YOLO: no sports ball"
            return None
        i = int(res.boxes.conf.argmax())
        x1, y1, x2, y2 = res.boxes.xyxy[i].tolist()
        cx, cy, r = (x1 + x2) / 2, (y1 + y2) / 2, ((x2 - x1) + (y2 - y1)) / 4
        dist = focal_length_px(w) * BALL_DIAMETER_M / (2 * r) if r > 0 else None
        nx, ny = normalize(cx, cy, w, h)
        self.why = ""
        return Detection(centre_x(nx, dist), ny, int(cx), int(cy), r, dist)


class TargetDetector:
    def __init__(self):
        d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, ARUCO_DICT))
        self.detector = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())
        self.last_corners = None

    def detect(self, frame) -> Optional[Detection]:
        h, w = frame.shape[:2]
        corners, ids, _ = self.detector.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        self.last_corners = None
        if ids is None:
            return None
        for c, marker_id in zip(corners, ids.flatten()):
            if MARKER_ID != -1 and marker_id != MARKER_ID:
                continue
            pts = c.reshape(4, 2)
            cx, cy = pts.mean(axis=0)
            side = float(np.mean([np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)]))
            dist = focal_length_px(w) * MARKER_SIZE_M / side if side > 0 else None
            nx, ny = normalize(cx, cy, w, h)
            self.last_corners = pts
            return Detection(centre_x(nx, dist), ny, int(cx), int(cy), side, dist)
        return None


# =====================================================================
# 5. CONTROL (PID + state machine)
# =====================================================================
class PID:
    def __init__(self, kp, ki=0.0, kd=0.0, i_limit=1.0):
        self.kp, self.ki, self.kd, self.i_limit = kp, ki, kd, i_limit
        self.reset()

    def reset(self):
        self._integral, self._prev_error, self._prev_time = 0.0, None, None

    def update(self, error, now):
        dt = 0.0 if self._prev_time is None else max(1e-3, now - self._prev_time)
        if dt:
            self._integral = max(-self.i_limit, min(self.i_limit, self._integral + error * dt))
        deriv = 0.0 if (self._prev_error is None or not dt) else (error - self._prev_error) / dt
        self._prev_error, self._prev_time = error, now
        return self.kp * error + self.ki * self._integral + self.kd * deriv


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


def mix(forward, steer):
    """forward/steer (-1..1) -> left/right wheel speeds. Positive steer turns RIGHT."""
    left, right = forward + steer, forward - steer
    m = max(1.0, abs(left), abs(right))
    return left / m, right / m


class Controller:
    def __init__(self, chase: bool = False):
        self.chase = chase
        self.steer_pid = PID(STEER_KP, STEER_KI, STEER_KD)
        self.state = State.SEARCH
        self.state_since = 0.0
        self.last_ball: Optional[Detection] = None
        self.last_ball_time = -1e9
        self.last_target_time = -1e9
        self.orbit_dir = 1

    def _set_state(self, s, now):
        if s != self.state:
            self.state, self.state_since = s, now
            self.steer_pid.reset()

    def _steer_to(self, x, setpoint, now):
        return max(-1.0, min(1.0, self.steer_pid.update(x - setpoint, now)))

    def update(self, ball, target, now, _depth=0) -> Command:
        if _depth > 4:
            return Command(0.0, 0.0, self.state, "")
        if ball is not None:
            self.last_ball, self.last_ball_time = ball, now
        if target is not None:
            self.last_target_time = now
        ball_lost = (now - self.last_ball_time) > BALL_LOST_TIMEOUT_S
        b = ball if ball is not None else (None if ball_lost else self.last_ball)

        if self.state == State.SEARCH:
            if b is not None:
                self._set_state(State.APPROACH, now)
            else:
                phase = (now - self.state_since) % (SEARCH_TURN_S + SEARCH_LOOK_S)
                if phase > SEARCH_TURN_S:
                    return Command(0.0, 0.0, self.state, "looking")
                direction = 1 if (self.last_ball is None or self.last_ball.x >= 0) else -1
                l, r = mix(0.0, direction * SEARCH_TURN_SPEED)
                return Command(l, r, self.state, "turning " + ("R" if direction > 0 else "L"))

        if self.state == State.APPROACH:
            if b is None:
                self._set_state(State.SEARCH, now)
                return self.update(None, target, now, _depth + 1)
            if b.distance_m is not None and b.distance_m < NEAR_DISTANCE_M:
                self._set_state(State.SHOOT if self.chase else State.ALIGN, now)
                return self.update(ball, target, now, _depth + 1)
            steer = self._steer_to(b.x, 0.0, now)
            fwd = APPROACH_SPEED if abs(b.x) < 0.35 else 0.0   # far off-centre: turn on the spot first
            l, r = mix(fwd, steer)
            return Command(l, r, self.state, f"ball {b.distance_m or 0:.2f}m x={b.x:+.2f}")

        if self.state == State.ALIGN:
            if b is None:
                self._set_state(State.SEARCH, now)
                return self.update(None, target, now, _depth + 1)
            if b.distance_m is not None and b.distance_m > NEAR_DISTANCE_M * 1.6:
                self._set_state(State.APPROACH, now)
                return self.update(ball, target, now, _depth + 1)

            if target is not None:
                err = target.x - b.x
                self.orbit_dir = 1 if err > 0 else -1
                if abs(err) < ALIGN_TOLERANCE:
                    if abs(b.x) < CENTERED_TOLERANCE:
                        self._set_state(State.SHOOT, now)
                        return self.update(ball, target, now, _depth + 1)
                    l, r = mix(0.0, self._steer_to(b.x, 0.0, now) * 0.6)
                    return Command(l, r, self.state, "lined up, centring")
                note = f"orbit {'L' if self.orbit_dir > 0 else 'R'} err={err:+.2f}"
            else:
                waited = now - max(self.state_since, self.last_target_time)
                if waited > ALIGN_NO_TARGET_S:
                    self._set_state(State.SHOOT, now)      # no marker in sight: just push
                    return self.update(ball, target, now, _depth + 1)
                note = f"no marker ({waited:.1f}s)"

            steer = self._steer_to(b.x, self.orbit_dir * ORBIT_BALL_OFFSET, now)
            fwd = ORBIT_SPEED
            if b.distance_m is not None and b.distance_m < TOO_CLOSE_M:
                fwd = -ORBIT_SPEED * 0.5
            l, r = mix(fwd, steer)
            return Command(l, r, self.state, note)

        if self.state == State.SHOOT:
            if now - self.state_since > SHOOT_DURATION_S:
                self._set_state(State.SEARCH, now)        # done: go find the ball again
                return Command(0.0, 0.0, self.state, "shot done")
            steer = self._steer_to(b.x, 0.0, now) * 0.5 if b is not None else 0.0
            l, r = mix(SHOOT_SPEED, steer)
            return Command(l, r, self.state, "SHOOT!")

        return Command(0.0, 0.0, self.state, "idle")


# =====================================================================
# 6. DEBUG VIEW
# =====================================================================
STATE_COLORS = {"SEARCH": (200, 200, 200), "APPROACH": (0, 200, 255),
                "ALIGN": (255, 180, 0), "SHOOT": (0, 0, 255), "CHECK": (0, 255, 0)}


def _bar(img, x, y, value, label):
    h = 60
    cv2.rectangle(img, (x, y - h), (x + 18, y + h), (80, 80, 80), 1)
    end = int(y - value * h)
    color = (0, 220, 0) if value >= 0 else (0, 0, 220)
    cv2.rectangle(img, (x + 2, min(y, end)), (x + 16, max(y, end)), color, -1)
    cv2.putText(img, label, (x + 2, y + h + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)


def draw(frame, ball, target, target_corners, cmd, fps, paused=False, why="", hsv_range=None):
    out = frame.copy()
    h, w = out.shape[:2]
    cv2.line(out, (w // 2, 0), (w // 2, h), (90, 90, 90), 1)
    cv2.rectangle(out, (w // 2 - 30, h // 2 - 30), (w // 2 + 30, h // 2 + 30), (0, 255, 0), 1)  # calibration box
    if target is not None:
        if target_corners is not None:
            cv2.polylines(out, [np.int32(target_corners)], True, (255, 0, 255), 2)
        txt = f"target {target.distance_m:.2f}m" if target.distance_m else "target"
        cv2.putText(out, txt, (target.cx + 5, target.cy - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
    if ball is not None:
        cv2.circle(out, (ball.cx, ball.cy), int(ball.size_px), (0, 255, 0), 2)
        cv2.circle(out, (ball.cx, ball.cy), 3, (0, 255, 0), -1)
        txt = f"ball {ball.distance_m:.2f}m" if ball.distance_m else "ball"
        cv2.putText(out, txt, (ball.cx + 8, ball.cy), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    elif why:
        cv2.putText(out, why, (8, h - 36), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
    name = cmd.state if isinstance(cmd.state, str) else cmd.state.name
    cv2.rectangle(out, (0, 0), (w, 28), (0, 0, 0), -1)
    cv2.putText(out, f"{name}  {cmd.note}", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                STATE_COLORS.get(name, (255, 255, 255)), 2)
    cv2.putText(out, f"{fps:4.1f} fps", (w - 90, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    if hsv_range:
        cv2.putText(out, f"HSV {hsv_range[0]}-{hsv_range[1]}", (8, h - 58),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    if paused:
        cv2.putText(out, "PAUSED (motors off) - press P", (8, h - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    _bar(out, w - 60, h - 90, cmd.left, "L")
    _bar(out, w - 32, h - 90, cmd.right, "R")
    return out


def handle_calibrate(frame, detector):
    res = calibrate_from_patch(frame)
    if res is None:
        print("[CAL] Not enough colour in the green box -- hold the ball closer, filling the box.")
        return
    detector.lower, detector.upper = res
    print("\n[CAL] Ball colour learned. To keep it, paste into the SETTINGS:")
    print(f"HSV_LOWER = {res[0]}\nHSV_UPPER = {res[1]}\n")


# =====================================================================
# 7. TEST MODES
# =====================================================================
def test_motors(sim: bool):
    """Wheels LIFTED. Watch each step and check it matches the printed text."""
    setup_gpio(sim)
    robot = make_robot()
    steps = [("LEFT wheel FORWARD only", 0.7, 0.0),
             ("RIGHT wheel FORWARD only", 0.0, 0.7),
             ("BOTH FORWARD (robot drives forward)", 0.7, 0.7),
             ("TURN RIGHT on the spot (left fwd, right back)", 0.7, -0.7),
             ("TURN LEFT on the spot (left back, right fwd)", -0.7, 0.7)]
    try:
        for text, l, r in steps:
            input(f"\nNext: {text}. Press Enter to run 2 s...")
            drive(robot, l, r)
            time.sleep(2)
            robot.stop()
        print("\nIf a step was wrong:")
        print(" - The OTHER wheel moved  -> swap the LEFT_* and RIGHT_* pin numbers in SETTINGS.")
        print(" - Right wheel, wrong way -> flip INVERT_LEFT / INVERT_RIGHT for that wheel.")
        print(" - Turns are mirrored     -> one of the two problems above; fix it before running the robot.")
    finally:
        robot.stop()
        robot.close()


def run(args):
    sim = args.sim or bool(args.video)
    check_only = args.check_vision
    steer_only = args.test_steer

    if not check_only:
        setup_gpio(sim)
    camera = open_camera(sim, args.video)
    robot = None if check_only else make_robot()
    ultrasonic = None if (check_only or steer_only) else make_ultrasonic(sim)
    ball_detector = YoloBallDetector() if args.detector == "yolo" else BallDetector()
    target_detector = TargetDetector()
    controller = Controller(chase=args.chase)
    steer_pid = PID(STEER_KP, STEER_KI, STEER_KD)

    paused = args.start_paused
    show_mask = False
    fps, last_t, last_print, seen_count, frames = 0.0, time.monotonic(), 0.0, 0, 0
    period = 1.0 / LOOP_HZ
    mode = "CHECK-VISION" if check_only else "TEST-STEER" if steer_only else \
        ("VIDEO" if args.video else "SIM" if args.sim else "ROBOT") + (" chase" if args.chase else "")
    print(f"Running ({mode}, detector={args.detector}). Ctrl+C to stop.", flush=True)

    try:
        while True:
            loop_start = time.monotonic()
            frame = camera.read()
            if frame is None:
                print("No frame from camera")
                break

            ball = ball_detector.detect(frame)
            target = target_detector.detect(frame)
            now = time.monotonic()
            frames += 1
            seen_count += ball is not None

            if check_only:
                note = f"ball seen in {100 * seen_count // max(1, frames)}% of frames"
                cmd = Command(0.0, 0.0, "CHECK", note)
            elif steer_only:
                if ball is None:
                    cmd = Command(0.0, 0.0, "CHECK", "no ball: robot waits")
                    steer_pid.reset()
                else:
                    s = max(-1.0, min(1.0, steer_pid.update(ball.x, now)))
                    l, r = mix(0.0, s if abs(ball.x) > 0.08 else 0.0)
                    cmd = Command(l, r, "CHECK", f"turning to face ball x={ball.x:+.2f}")
            else:
                cmd = controller.update(ball, target, now)
                if ultrasonic is not None and cmd.state == State.SEARCH:
                    d = ultrasonic.distance * 100.0
                    if d < OBSTACLE_CM:
                        cmd = Command(-0.4, -0.1, cmd.state, f"obstacle {d:.0f}cm!")

            if robot is not None:
                if paused:
                    robot.stop()
                    cmd = Command(0.0, 0.0, cmd.state, cmd.note)
                else:
                    drive(robot, cmd.left, cmd.right)

            if (args.verbose or args.no_display) and now - last_print > 0.5:
                name = cmd.state if isinstance(cmd.state, str) else cmd.state.name
                info = f"ball x={ball.x:+.2f} d={ball.distance_m:.2f}m" if ball else f"no ball: {ball_detector.why}"
                print(f"[{name}] L={cmd.left:+.2f} R={cmd.right:+.2f} {cmd.note} | {info}", flush=True)
                last_print = now

            dt, last_t = now - last_t, now
            fps = 0.9 * fps + 0.1 * (1 / dt if dt > 0 else 0)

            if not args.no_display:
                view = draw(frame, ball, target, target_detector.last_corners, cmd, fps, paused,
                            ball_detector.why, (ball_detector.lower, ball_detector.upper))
                cv2.imshow("football robot", view)
                if show_mask and ball_detector.last_mask is not None:
                    cv2.imshow("ball mask", ball_detector.last_mask)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
                if key == ord("p"):
                    paused = not paused
                if key == ord("m"):
                    show_mask = not show_mask
                    if not show_mask:
                        cv2.destroyWindow("ball mask")
                if key == ord("c") and isinstance(ball_detector, BallDetector):
                    handle_calibrate(frame, ball_detector)

            sleep = period - (time.monotonic() - loop_start)
            if sleep > 0:
                time.sleep(sleep)
    except KeyboardInterrupt:
        pass
    finally:
        if robot is not None:
            robot.stop()
            robot.close()
        if ultrasonic is not None:
            ultrasonic.close()
        camera.release()
        cv2.destroyAllWindows()
        print("Stopped.")


# =====================================================================
# 8. TOOLS + MAIN
# =====================================================================
def make_marker(marker_id: int):
    dpi = 300
    page_w, page_h = round(29.7 / 2.54 * dpi), round(21.0 / 2.54 * dpi)
    side = round(18.0 / 2.54 * dpi)
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, ARUCO_DICT))
    marker = cv2.aruco.generateImageMarker(d, marker_id, side)
    page = np.full((page_h, page_w), 255, np.uint8)
    y, x = (page_h - side) // 2, (page_w - side) // 2
    page[y:y + side, x:x + side] = marker
    out = f"marker_{marker_id}_A4.png"
    cv2.imwrite(out, page)
    print(f"Saved {out}. Print at 100%, measure the black square, set MARKER_SIZE_M.")


def parse_args():
    p = argparse.ArgumentParser(description="Football robot (GPIO Zero)")
    p.add_argument("--sim", action="store_true", help="webcam + mock GPIO pins")
    p.add_argument("--video", help="use a video file instead of a camera")
    p.add_argument("--no-display", action="store_true", help="run headless (prints status)")
    p.add_argument("--verbose", action="store_true", help="print status twice a second")
    p.add_argument("--start-paused", action="store_true", help="start with motors off (P to start)")
    p.add_argument("--chase", action="store_true", help="simple mode: find the ball and push it")
    p.add_argument("--detector", choices=["hsv", "yolo"], default="hsv")
    p.add_argument("--check-vision", action="store_true", help="camera + detection only, no motors")
    p.add_argument("--test-motors", action="store_true", help="step-by-step wheel direction test")
    p.add_argument("--test-steer", action="store_true", help="robot only turns to face the ball")
    p.add_argument("--make-marker", action="store_true")
    return p.parse_args()


def main():
    args = parse_args()
    if args.make_marker:
        make_marker(MARKER_ID if MARKER_ID >= 0 else 0)
        return
    if args.test_motors:
        test_motors(args.sim)
        return
    if args.start_paused and args.no_display:
        print("--start-paused needs the window (P un-pauses). Drop one of the two flags.")
        return
    run(args)


if __name__ == "__main__":
    main()
