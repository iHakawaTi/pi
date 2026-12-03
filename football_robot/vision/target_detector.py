"""
Target detector: finds a printed ArUco marker that marks where the ball
should be shot (a goal, or a marker held/worn by the playmate).

Later (V3) this can be swapped for a person detector with the same interface.
"""
from typing import Optional

import cv2
import numpy as np

from config import TargetConfig, CameraConfig
from vision.types import Detection, focal_length_px, normalize


class ArucoTargetDetector:
    def __init__(self, cfg: TargetConfig, cam: CameraConfig):
        self.cfg = cfg
        self.cam = cam
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg.aruco_dict))
        self.detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        self.last_corners = None

    def detect(self, frame) -> Optional[Detection]:
        h, w = frame.shape[:2]
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        self.last_corners = None
        if ids is None:
            return None

        for c, marker_id in zip(corners, ids.flatten()):
            if self.cfg.marker_id != -1 and marker_id != self.cfg.marker_id:
                continue
            pts = c.reshape(4, 2)
            cx, cy = pts.mean(axis=0)
            side = float(np.mean([np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)]))
            f = focal_length_px(w, self.cam.hfov_deg)
            dist = f * self.cfg.marker_size_m / side if side > 0 else None
            nx, ny = normalize(cx, cy, w, h)
            self.last_corners = pts
            return Detection(nx, ny, int(cx), int(cy), side, dist)
        return None
