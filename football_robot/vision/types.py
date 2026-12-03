from dataclasses import dataclass
from typing import Optional
import math


@dataclass
class Detection:
    """Something seen in the frame (the ball or the target)."""
    x: float                     # horizontal position, -1 (left edge) .. +1 (right edge)
    y: float                     # vertical position,   -1 (top)       .. +1 (bottom)
    cx: int                      # centre in pixels (for drawing)
    cy: int
    size_px: float               # ball radius / marker side length in pixels
    distance_m: Optional[float]  # rough distance estimate, None if unknown
    confidence: float = 1.0


def focal_length_px(frame_width: int, hfov_deg: float) -> float:
    return (frame_width / 2) / math.tan(math.radians(hfov_deg) / 2)


def normalize(cx: float, cy: float, w: int, h: int) -> tuple[float, float]:
    return (cx - w / 2) / (w / 2), (cy - h / 2) / (h / 2)
