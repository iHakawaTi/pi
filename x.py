"""
Football robot -- everything in one file, hardware via GPIO Zero.

    python football_robot.py                  # on the Pi (real motors + sensor)
    python football_robot.py --sim            # laptop: webcam + GPIO Zero mock pins
    python football_robot.py --sim --video ball.mp4
    python football_robot.py --no-display     # Pi over SSH
    python football_robot.py --start-paused   # motors off until you press P
    python football_robot.py --tune           # HSV sliders for your ball colour
    python football_robot.py --make-marker    # writes marker_0_A4.png (the target, A4 landscape)

Keys: Q quit, P pause/resume motors, M show colour mask.

States:
    SEARCH   -> spin in place until the ball is seen
    APPROACH -> drive to the ball, keeping it centred
    ALIGN    -> orbit the ball until the target marker is directly behind it
    SHOOT    -> drive straight through the ball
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
CAMERA_OFFSET_M = 0.07      # camera distance right of the robot's centre, measure it

# Ball (HSV colour range: find yours with --tune)
HSV_LOWER = (17, 120, 50)  # yellow ball (measured from photo)
HSV_UPPER = (32, 255, 255)
MIN_RADIUS_PX = 10           # raise if it still sees small false blobs
MIN_CIRCULARITY = 0.55
BALL_DIAMETER_M = 0.159       # handball-sized: circumference / 3.14, measure yours

# Target (printed ArUco marker)
ARUCO_DICT = "DICT_4X4_50"
MARKER_ID = 0               # -1 = any id
MARKER_SIZE_M = 0.18         # black square side on the printed A4, measure it

# Motors: L298N, BCM pin numbers (GPIO Zero uses BCM by default)
LEFT_FORWARD, LEFT_BACKWARD, LEFT_ENABLE = 5, 6, 12      # IN1, IN2, ENA
RIGHT_FORWARD, RIGHT_BACKWARD, RIGHT_ENABLE = 20, 21, 13  # IN3, IN4, ENB
INVERT_LEFT = False
INVERT_RIGHT = True
MAX_SPEED = 1.0             # global cap 0..1
MIN_EFFECTIVE = 0.4       # PWM below this stalls the TT motors

# Ultrasonic HC-SR04 (ECHO through the 1k/2k voltage divider!)
ULTRASONIC_ENABLED = True
TRIGGER_PIN, ECHO_PIN = 23, 24
ULTRASONIC_MAX_M = 2.0
OBSTACLE_CM = 15.0

# Control
LOOP_HZ = 30.0
STEER_KP, STEER_KI, STEER_KD = 0.25, 0.0, 0.03
SEARCH_TURN_SPEED = 0.08
SEARCH_TURN_S = 0.15         # search: turn this long...
SEARCH_LOOK_S = 0.45         # ...then stand still this long to look
APPROACH_SPEED = 0.25
NEAR_DISTANCE_M = 0.60       # bigger ball -> start circling earlier
ORBIT_SPEED = 0.30
ORBIT_BALL_OFFSET = 0.25
TOO_CLOSE_M = 0.20
ALIGN_TOLERANCE = 0.07
CENTERED_TOLERANCE = 0.15
TARGET_SEARCH_TIMEOUT_S = 10.0
SHOOT_SPEED = 0.90
SHOOT_DURATION_S = 1.0
BALL_LOST_TIMEOUT_S = 0.6


# =====================================================================
# 2. HARDWARE (GPIO Zero)
# =====================================================================
def setup_gpio(sim: bool):
    """In --sim, GPIO Zero's mock pins replace the real ones, so the same
    motor code runs on a laptop."""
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
        return None  # in --sim there's no sensor, so the path is always clear
    from gpiozero import DistanceSensor
    return DistanceSensor(echo=ECHO_PIN, trigger=TRIGGER_PIN, max_distance=ULTRASONIC_MAX_M)


# =====================================================================
# 3. CAMERA
# =====================================================================
class PiCamera:
    def __init__(self):
        from picamera2 import Picamera2  # only on the Pi
        self.cam = Picamera2()
        # "RGB888" in Picamera2 is BGR byte order -> works directly with OpenCV
        conf = self.cam.create_video_configuration(
            main={"size": (CAM_WIDTH, CAM_HEIGHT), "format": "RGB888"},
            controls={"FrameRate": CAM_FPS})
        self.cam.configure(conf)
        self.cam.start()

    def read(self):
        frame = self.cam.capture_array()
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
        if not ok and self.is_file:  # loop video files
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
    x: float                     # -1 (left) .. +1 (right)
    y: float                     # -1 (top)  .. +1 (bottom)
    cx: int                      # centre in pixels (for drawing)
    cy: int
    size_px: float               # ball radius / marker side in pixels
    distance_m: Optional[float]


def focal_length_px(frame_width: int) -> float:
    return (frame_width / 2) / math.tan(math.radians(HFOV_DEG) / 2)


def normalize(cx, cy, w, h):
    return (cx - w / 2) / (w / 2), (cy - h / 2) / (h / 2)


def centre_x(x, dist):
    """Correct x because the camera is not in the middle of the robot."""
    if not dist:
        return x
    return x + CAMERA_OFFSET_M / (dist * math.tan(math.radians(HFOV_DEG) / 2))


def hsv_mask(hsv, lower, upper):
    lo, hi = np.array(lower), np.array(upper)
    if lo[0] <= hi[0]:
        return cv2.inRange(hsv, lo, hi)
    # hue wraps around 180 (red)
    return cv2.inRange(hsv, lo, np.array([179, hi[1], hi[2]])) | \
        cv2.inRange(hsv, np.array([0, lo[1], lo[2]]), hi)


class BallDetector:
    """Largest round blob of the ball's colour."""

    def __init__(self):
        self.kernel = np.ones((5, 5), np.uint8)
        self.close_kernel =cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(25,25))
        self.last_mask = None

    def detect(self, frame) -> Optional[Detection]:
        h, w = frame.shape[:2]
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (7, 7), 0), cv2.COLOR_BGR2HSV)
        mask = hsv_mask(hsv, HSV_LOWER, HSV_UPPER)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.close_kernel)
        self.last_mask = mask

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best, best_area = None, 0.0
        for c in contours:
            area = cv2.contourArea(c)
            if area < math.pi * MIN_RADIUS_PX ** 2:
                continue
            perim = cv2.arcLength(c, True)
            circularity = 4 * math.pi * area / (perim * perim) if perim else 0
            if circularity >= MIN_CIRCULARITY and area > best_area:
                best, best_area = c, area
        if best is None:
            return None

        (cx, cy), r = cv2.minEnclosingCircle(best)
        dist = focal_length_px(w) * BALL_DIAMETER_M / (2 * r) if r > 0 else None
        nx, ny = normalize(cx, cy, w, h)
        nx = centre_x(nx, dist)
        return Detection(nx, ny, int(cx), int(cy), r, dist)


class TargetDetector:
    """Finds the printed ArUco marker."""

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
            nx = centre_x(nx, dist)
            self.last_corners = pts
            return Detection(nx, ny, int(cx), int(cy), side, dist)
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
    """forward/steer (-1..1) -> left/right wheel speeds. Positive steer turns right."""
    left, right = forward + steer, forward - steer
    m = max(1.0, abs(left), abs(right))
    return left / m, right / m


class Controller:
    """How ALIGN works: the robot is lined up when ball and target appear at the
    same x in the image. Target to the RIGHT of the ball -> orbit LEFT, done by
    driving forward while holding the ball off-centre to the right."""

    def __init__(self):
        self.steer_pid = PID(STEER_KP, STEER_KI, STEER_KD)
        self.state = State.SEARCH
        self.state_since = 0.0
        self.last_ball: Optional[Detection] = None
        self.last_ball_time = -1e9
        self.last_target_time = -1e9
        self.orbit_dir = 1  # +1 = orbit left (ball kept on right), -1 = orbit right

    def _set_state(self, s, now):
        if s != self.state:
            self.state, self.state_since = s, now
            self.steer_pid.reset()

    def _steer_to(self, x, setpoint, now):
        return max(-1.0, min(1.0, self.steer_pid.update(x - setpoint, now)))

    def update(self, ball, target, now) -> Command:
        if ball is not None:
            self.last_ball, self.last_ball_time = ball, now
        if target is not None:
            self.last_target_time = now
        ball_lost = (now - self.last_ball_time) > BALL_LOST_TIMEOUT_S
        # brief dropouts: keep using the last known ball position
        b = ball if ball is not None else (None if ball_lost else self.last_ball)

        if self.state == State.SEARCH:
            if b is not None:
                self._set_state(State.APPROACH, now)
            else:
                if now % (SEARCH_TURN_S + SEARCH_LOOK_S) > SEARCH_TURN_S:
                    return Command(0.0, 0.0, self.state, "looking for ball")
                direction = 1 if (self.last_ball is None or self.last_ball.cx >= CAM_WIDTH / 2) else -1
                l, r = mix(0.0, direction * SEARCH_TURN_SPEED)
                return Command(l, r, self.state, "looking for ball")

        if self.state == State.APPROACH:
            if b is None:
                self._set_state(State.SEARCH, now)
                return self.update(None, target, now)
            if b.distance_m is not None and b.distance_m < NEAR_DISTANCE_M:
                self._set_state(State.ALIGN, now)
            else:
                steer = self._steer_to(b.x, 0.0, now)
                fwd = APPROACH_SPEED * max(0.3, 1 - abs(b.x))  # slow down while turning
                l, r = mix(fwd, steer)
                return Command(l, r, self.state, f"ball {b.distance_m or 0:.2f}m")

        if self.state == State.ALIGN:
            if b is None:
                self._set_state(State.SEARCH, now)
                return self.update(None, target, now)
            if b.distance_m is not None and b.distance_m > NEAR_DISTANCE_M * 1.5:
                self._set_state(State.APPROACH, now)
                return self.update(ball, target, now)

            if target is not None:
                err = target.x - b.x
                self.orbit_dir = 1 if err > 0 else -1
                if abs(err) < ALIGN_TOLERANCE:
                    if abs(b.x) < CENTERED_TOLERANCE:
                        self._set_state(State.SHOOT, now)
                        return self.update(ball, target, now)
                    l, r = mix(0.0, self._steer_to(b.x, 0.0, now) * 0.6)
                    return Command(l, r, self.state, "lined up, centring")
                note = f"orbit {'L' if self.orbit_dir > 0 else 'R'} err={err:+.2f}"
            else:
                waited = now - max(self.state_since, self.last_target_time)
                if waited > TARGET_SEARCH_TIMEOUT_S:
                    self._set_state(State.SHOOT, now)  # give up and just push
                    return self.update(ball, target, now)
                note = f"orbit, no target ({waited:.1f}s)"

            steer = self._steer_to(b.x, self.orbit_dir * ORBIT_BALL_OFFSET, now)
            fwd = ORBIT_SPEED
            if b.distance_m is not None and b.distance_m < TOO_CLOSE_M:
                fwd = -ORBIT_SPEED * 0.5  # back off a little
            l, r = mix(fwd, steer)
            return Command(l, r, self.state, note)

        if self.state == State.SHOOT:
            if now - self.state_since > SHOOT_DURATION_S:
                return Command(0.0, 0.0, self.state, "finished")
            steer = self._steer_to(b.x, 0.0, now) * 0.5 if b is not None else 0.0
            l, r = mix(SHOOT_SPEED, steer)
            return Command(l, r, self.state, "SHOOT!")

        return Command(0.0, 0.0, self.state, "idle")


# =====================================================================
# 6. DEBUG VIEW
# =====================================================================
STATE_COLORS = {"SEARCH": (200, 200, 200), "APPROACH": (0, 200, 255),
                "ALIGN": (255, 180, 0), "SHOOT": (0, 0, 255)}


def _bar(img, x, y, value, label):
    h = 60
    cv2.rectangle(img, (x, y - h), (x + 18, y + h), (80, 80, 80), 1)
    end = int(y - value * h)
    color = (0, 220, 0) if value >= 0 else (0, 0, 220)
    cv2.rectangle(img, (x + 2, min(y, end)), (x + 16, max(y, end)), color, -1)
    cv2.putText(img, label, (x + 2, y + h + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)


def draw(frame, ball, target, target_corners, cmd, fps, paused=False):
    out = frame.copy()
    h, w = out.shape[:2]
    cv2.line(out, (w // 2, 0), (w // 2, h), (90, 90, 90), 1)
    if target is not None:
        if target_corners is not None:
            cv2.polylines(out, [np.int32(target_corners)], True, (255, 0, 255), 2)
        cv2.line(out, (target.cx, 0), (target.cx, h), (255, 0, 255), 1)
        txt = f"target {target.distance_m:.2f}m" if target.distance_m else "target"
        cv2.putText(out, txt, (target.cx + 5, target.cy - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
    if ball is not None:
        cv2.circle(out, (ball.cx, ball.cy), int(ball.size_px), (0, 255, 0), 2)
        cv2.circle(out, (ball.cx, ball.cy), 3, (0, 255, 0), -1)
        txt = f"ball {ball.distance_m:.2f}m" if ball.distance_m else "ball"
        cv2.putText(out, txt, (ball.cx + 8, ball.cy), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    name = cmd.state.name
    cv2.rectangle(out, (0, 0), (w, 28), (0, 0, 0), -1)
    cv2.putText(out, f"{name}  {cmd.note}", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                STATE_COLORS.get(name, (255, 255, 255)), 2)
    cv2.putText(out, f"{fps:4.1f} fps", (w - 90, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    if paused:
        cv2.putText(out, "PAUSED (motors off) - press P", (8, h - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    _bar(out, w - 60, h - 90, cmd.left, "L")
    _bar(out, w - 32, h - 90, cmd.right, "R")
    return out


# =====================================================================
# 7. TOOLS (--make-marker, --tune)
# =====================================================================
def make_marker(marker_id: int):
    """Landscape A4 page at 300 DPI with an 18 cm marker in the middle."""
    dpi = 300
    page_w, page_h = round(29.7 / 2.54 * dpi), round(21.0 / 2.54 * dpi)   # 3508 x 2480 px
    side = round(18.0 / 2.54 * dpi)                                       # 18 cm black square
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, ARUCO_DICT))
    marker = cv2.aruco.generateImageMarker(d, marker_id, side)
    page = np.full((page_h, page_w), 255, np.uint8)
    y, x = (page_h - side) // 2, (page_w - side) // 2
    page[y:y + side, x:x + side] = marker
    out = f"marker_{marker_id}_A4.png"
    cv2.imwrite(out, page)
    print(f"Saved {out} (A4 landscape, 300 DPI, {ARUCO_DICT} id {marker_id}).")
    print("Print at 100% / actual size, then measure the black square and set MARKER_SIZE_M.")


def tune_hsv(sim: bool):
    """Move the sliders until only the ball is white. S prints values, Q quits."""
    cam = open_camera(sim)
    cv2.namedWindow("tuner")
    for name, val, mx in [("H min", HSV_LOWER[0], 179), ("S min", HSV_LOWER[1], 255),
                          ("V min", HSV_LOWER[2], 255), ("H max", HSV_UPPER[0], 179),
                          ("S max", HSV_UPPER[1], 255), ("V max", HSV_UPPER[2], 255)]:
        cv2.createTrackbar(name, "tuner", val, mx, lambda _: None)
    try:
        while True:
            frame = cam.read()
            if frame is None:
                break
            g = lambda n: cv2.getTrackbarPos(n, "tuner")  # noqa: E731
            lo = (g("H min"), g("S min"), g("V min"))
            hi = (g("H max"), g("S max"), g("V max"))
            hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (7, 7), 0), cv2.COLOR_BGR2HSV)
            cv2.imshow("camera", frame)
            cv2.imshow("tuner", hsv_mask(hsv, lo, hi))
            key = cv2.waitKey(1) & 0xFF
            if key == ord("s"):
                print(f"HSV_LOWER = {lo}\nHSV_UPPER = {hi}")
            if key == ord("q"):
                break
    finally:
        cam.release()
        cv2.destroyAllWindows()


# =====================================================================
# 8. MAIN LOOP
# =====================================================================
def parse_args():
    p = argparse.ArgumentParser(description="Football robot (GPIO Zero)")
    p.add_argument("--sim", action="store_true", help="webcam + mock GPIO pins (no Pi hardware)")
    p.add_argument("--video", help="use a video file instead of a camera")
    p.add_argument("--no-display", action="store_true", help="run headless")
    p.add_argument("--verbose", action="store_true", help="print motor commands")
    p.add_argument("--start-paused", action="store_true", help="start with motors disabled")
    p.add_argument("--tune", action="store_true", help="HSV colour tuner")
    p.add_argument("--make-marker", action="store_true", help="save the target marker PNG")
    return p.parse_args()


def main():
    args = parse_args()
    sim = args.sim or bool(args.video)

    if args.make_marker:
        make_marker(MARKER_ID if MARKER_ID >= 0 else 0)
        return
    if args.tune:
        tune_hsv(sim)
        return
    if args.start_paused and args.no_display:
        print("--start-paused needs the window (P un-pauses). Drop one of the two flags.")
        return

    setup_gpio(sim)
    camera = open_camera(sim, args.video)
    robot = make_robot()
    ultrasonic = make_ultrasonic(sim)
    ball_detector = BallDetector()
    target_detector = TargetDetector()
    controller = Controller()

    paused = args.start_paused
    show_mask = False
    fps, last_t, last_print = 0.0, time.monotonic(), 0.0
    period = 1.0 / LOOP_HZ
    mode = "VIDEO" if args.video else ("SIM" if args.sim else "ROBOT")
    print(f"Running ({mode}). Ctrl+C to stop.", flush=True)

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
            cmd = controller.update(ball, target, now)

            # Safety: obstacle ahead while searching -> back up and turn.
            # (Only in SEARCH: when approaching, the sensor would see the ball.)
            if ultrasonic is not None and cmd.state == State.SEARCH:
                d = ultrasonic.distance * 100.0
                if d < OBSTACLE_CM:
                    cmd = Command(-0.4, -0.1, cmd.state, f"obstacle {d:.0f}cm!")

            if paused:
                robot.stop()
                cmd = Command(0.0, 0.0, cmd.state, cmd.note)
            else:
                drive(robot, cmd.left, cmd.right)

            if args.verbose and now - last_print > 0.5:
                print(f"[MOTORS] L={cmd.left:+.2f}  R={cmd.right:+.2f}  {cmd.state.name} {cmd.note}")
                last_print = now

            dt, last_t = now - last_t, now
            fps = 0.9 * fps + 0.1 * (1 / dt if dt > 0 else 0)

            if not args.no_display:
                view = draw(frame, ball, target, target_detector.last_corners, cmd, fps, paused)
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

            sleep = period - (time.monotonic() - loop_start)
            if sleep > 0:
                time.sleep(sleep)
    except KeyboardInterrupt:
        pass
    finally:
        robot.stop()   # ALWAYS stop the motors on exit
        robot.close()
        if ultrasonic is not None:
            ultrasonic.close()
        camera.release()
        cv2.destroyAllWindows()
        print("Stopped.")


if __name__ == "__main__":
    main()
