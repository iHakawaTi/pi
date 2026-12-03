"""Draws detections, state and wheel speeds on the frame for debugging."""
import cv2
import numpy as np

STATE_COLORS = {
    "SEARCH": (200, 200, 200),
    "APPROACH": (0, 200, 255),
    "ALIGN": (255, 180, 0),
    "SHOOT": (0, 0, 255),
}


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
        cv2.putText(out, "PAUSED (motors off) - press P", (8, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

    _bar(out, w - 60, h - 90, cmd.left, "L")
    _bar(out, w - 32, h - 90, cmd.right, "R")
    return out
