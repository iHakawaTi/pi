"""
All tunable settings in one place.

Edit these values once the hardware arrives -- pin numbers, ball colour,
speeds and thresholds. Nothing else in the codebase should hard-code them.
"""
from dataclasses import dataclass, field


@dataclass
class CameraConfig:
    width: int = 640
    height: int = 480
    fps: int = 30
    webcam_index: int = 0          # used in --sim mode
    hfov_deg: float = 66.0         # horizontal field of view: Pi Cam Module 3 ~66, v2 ~62
    flip_180: bool = False         # set True if the camera is mounted upside down


@dataclass
class BallConfig:
    detector: str = "hsv"          # "hsv" (colour) or "yolo"
    # HSV range for the ball -- tune with tools/hsv_tuner.py.
    # Default is roughly orange. For red, hue wraps: use lower=(170,..) upper=(10,..)
    hsv_lower: tuple = (5, 120, 120)
    hsv_upper: tuple = (22, 255, 255)
    min_radius_px: int = 6         # ignore blobs smaller than this
    min_circularity: float = 0.55  # 1.0 = perfect circle
    diameter_m: float = 0.10       # real ball diameter, used for distance estimate
    # YOLO settings (COCO class 32 = "sports ball")
    yolo_model: str = "yolo11n.pt"
    yolo_conf: float = 0.35
    yolo_imgsz: int = 320
    yolo_class_id: int = 32


@dataclass
class TargetConfig:
    # The target (goal / playmate spot) is marked with a printed ArUco marker.
    # Generate one with: python tools/make_marker.py
    aruco_dict: str = "DICT_4X4_50"
    marker_id: int = 0             # -1 = accept any marker id
    marker_size_m: float = 0.15    # printed side length, for distance estimate


@dataclass
class MotorConfig:
    # L298N wiring, BCM pin numbers. ENA/ENB must be PWM-capable for speed control.
    left_en: int = 12
    left_in1: int = 5
    left_in2: int = 6
    right_en: int = 13
    right_in1: int = 20
    right_in2: int = 21
    invert_left: bool = False      # flip if a wheel spins the wrong way
    invert_right: bool = False
    max_speed: float = 1.0         # global cap, 0..1 (lower it if the robot is too fast)
    min_effective: float = 0.35    # PWM below this usually stalls the kit's TT gear motors


@dataclass
class UltrasonicConfig:
    # HC-SR04 from the kit. ECHO goes through a voltage divider (5V -> 3.3V)!
    enabled: bool = True
    trigger_pin: int = 23
    echo_pin: int = 24
    max_distance_m: float = 2.0
    obstacle_cm: float = 15.0      # closer than this while searching -> back off


@dataclass
class ControlConfig:
    loop_hz: float = 30.0

    # Steering PID on the ball's horizontal position (-1 left .. +1 right)
    steer_kp: float = 0.6
    steer_ki: float = 0.0
    steer_kd: float = 0.08

    # SEARCH: spin in place looking for the ball
    search_turn_speed: float = 0.35

    # APPROACH: drive to the ball
    approach_speed: float = 0.45
    near_distance_m: float = 0.35  # closer than this -> start aligning behind it

    # ALIGN: orbit the ball until ball and target line up
    orbit_speed: float = 0.30
    orbit_ball_offset: float = 0.45  # keep ball this far off-centre while orbiting
    too_close_m: float = 0.15        # back off if the ball is closer than this
    align_tolerance: float = 0.07    # |target_x - ball_x| considered "lined up"
    centered_tolerance: float = 0.15 # |ball_x| needed before shooting
    target_search_timeout_s: float = 10.0  # never saw the target -> push anyway

    # SHOOT: drive through the ball
    shoot_speed: float = 0.90
    shoot_duration_s: float = 1.0

    # How long the ball can disappear before we fall back to SEARCH
    ball_lost_timeout_s: float = 0.6


@dataclass
class Config:
    camera: CameraConfig = field(default_factory=CameraConfig)
    ball: BallConfig = field(default_factory=BallConfig)
    target: TargetConfig = field(default_factory=TargetConfig)
    motors: MotorConfig = field(default_factory=MotorConfig)
    ultrasonic: UltrasonicConfig = field(default_factory=UltrasonicConfig)
    control: ControlConfig = field(default_factory=ControlConfig)


CONFIG = Config()
