"""
Camera sources with one interface: read() -> BGR frame or None, release().

- PiCamera:    Raspberry Pi Camera via Picamera2 (on the robot)
- OpenCVCamera: laptop webcam or a video file (for testing without hardware)
"""
import cv2

from config import CameraConfig


class PiCamera:
    def __init__(self, cfg: CameraConfig):
        from picamera2 import Picamera2  # only available on the Pi
        self.cfg = cfg
        self.cam = Picamera2()
        # "RGB888" in Picamera2 is actually BGR byte order -> works directly with OpenCV
        conf = self.cam.create_video_configuration(
            main={"size": (cfg.width, cfg.height), "format": "RGB888"},
            controls={"FrameRate": cfg.fps},
        )
        self.cam.configure(conf)
        self.cam.start()

    def read(self):
        frame = self.cam.capture_array()
        if self.cfg.flip_180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        return frame

    def release(self):
        self.cam.stop()


class OpenCVCamera:
    def __init__(self, cfg: CameraConfig, source=None):
        self.cfg = cfg
        self.is_file = isinstance(source, str)
        self.cap = cv2.VideoCapture(source if source is not None else cfg.webcam_index)
        if not self.cap.isOpened():
            raise RuntimeError(f"Could not open camera/video source: {source or cfg.webcam_index}")
        if not self.is_file:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.height)

    def read(self):
        ok, frame = self.cap.read()
        if not ok and self.is_file:  # loop video files
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, frame = self.cap.read()
        if not ok:
            return None
        frame = cv2.resize(frame, (self.cfg.width, self.cfg.height))
        if self.cfg.flip_180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        return frame

    def release(self):
        self.cap.release()


def open_camera(cfg: CameraConfig, sim: bool, video: str | None = None):
    if video:
        return OpenCVCamera(cfg, video)
    if sim:
        return OpenCVCamera(cfg)
    return PiCamera(cfg)
