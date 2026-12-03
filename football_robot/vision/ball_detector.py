"""
Ball detectors. Both expose the same interface:

    detector.detect(frame_bgr) -> Detection | None

so the rest of the code doesn't care which one is used.
"""
from typing import Optional
import math

import cv2
import numpy as np

from config import BallConfig, CameraConfig
from vision.types import Detection, focal_length_px, normalize


class HSVBallDetector:
    """Finds the largest round blob of the ball's colour. Fast, no model needed."""

    def __init__(self, cfg: BallConfig, cam: CameraConfig):
        self.cfg = cfg
        self.cam = cam
        self.kernel = np.ones((5, 5), np.uint8)
        self.last_mask = None  # kept for the debug view

    def _mask(self, hsv):
        lo, hi = np.array(self.cfg.hsv_lower), np.array(self.cfg.hsv_upper)
        if lo[0] <= hi[0]:
            mask = cv2.inRange(hsv, lo, hi)
        else:  # hue wraps around 180 (red)
            mask = cv2.inRange(hsv, lo, np.array([179, hi[1], hi[2]])) | \
                   cv2.inRange(hsv, np.array([0, lo[1], lo[2]]), hi)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
        return mask

    def detect(self, frame) -> Optional[Detection]:
        h, w = frame.shape[:2]
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (7, 7), 0), cv2.COLOR_BGR2HSV)
        mask = self._mask(hsv)
        self.last_mask = mask

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best, best_area = None, 0.0
        for c in contours:
            area = cv2.contourArea(c)
            if area < math.pi * self.cfg.min_radius_px ** 2:
                continue
            perim = cv2.arcLength(c, True)
            circularity = 4 * math.pi * area / (perim * perim) if perim else 0
            if circularity < self.cfg.min_circularity:
                continue
            if area > best_area:
                best, best_area = c, area
        if best is None:
            return None

        (cx, cy), r = cv2.minEnclosingCircle(best)
        f = focal_length_px(w, self.cam.hfov_deg)
        dist = f * self.cfg.diameter_m / (2 * r) if r > 0 else None
        nx, ny = normalize(cx, cy, w, h)
        return Detection(nx, ny, int(cx), int(cy), r, dist)


class YoloBallDetector:
    """Uses an Ultralytics YOLO model ('sports ball' class). Heavier but robust to lighting.

    Tip for the Pi 5: export to NCNN for a big speed-up:
        yolo export model=yolo11n.pt format=ncnn imgsz=320
    then set BallConfig.yolo_model = "yolo11n_ncnn_model".
    """

    def __init__(self, cfg: BallConfig, cam: CameraConfig):
        from ultralytics import YOLO  # imported lazily so HSV mode needs no extra install
        self.cfg = cfg
        self.cam = cam
        self.model = YOLO(cfg.yolo_model)
        self.last_mask = None

    def detect(self, frame) -> Optional[Detection]:
        h, w = frame.shape[:2]
        res = self.model.predict(frame, imgsz=self.cfg.yolo_imgsz, conf=self.cfg.yolo_conf,
                                 classes=[self.cfg.yolo_class_id], verbose=False)[0]
        if res.boxes is None or len(res.boxes) == 0:
            return None
        i = int(res.boxes.conf.argmax())
        x1, y1, x2, y2 = res.boxes.xyxy[i].tolist()
        conf = float(res.boxes.conf[i])
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        r = ((x2 - x1) + (y2 - y1)) / 4
        f = focal_length_px(w, self.cam.hfov_deg)
        dist = f * self.cfg.diameter_m / (2 * r) if r > 0 else None
        nx, ny = normalize(cx, cy, w, h)
        return Detection(nx, ny, int(cx), int(cy), r, dist, conf)


def make_ball_detector(cfg: BallConfig, cam: CameraConfig):
    if cfg.detector == "yolo":
        return YoloBallDetector(cfg, cam)
    return HSVBallDetector(cfg, cam)
