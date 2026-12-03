"""
Find the HSV range for your ball. Hold the ball in front of the camera and
move the sliders until only the ball is white in the mask window.
Press S to print the values to paste into config.py, Q to quit.

    python tools/hsv_tuner.py          # laptop webcam
    python tools/hsv_tuner.py --pi     # Pi Camera
"""
import argparse
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from config import CONFIG  # noqa: E402
from camera import open_camera  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pi", action="store_true")
    args = ap.parse_args()
    cam = open_camera(CONFIG.camera, sim=not args.pi)

    lo, hi = CONFIG.ball.hsv_lower, CONFIG.ball.hsv_upper
    cv2.namedWindow("tuner")
    for name, val, mx in [("H min", lo[0], 179), ("S min", lo[1], 255), ("V min", lo[2], 255),
                          ("H max", hi[0], 179), ("S max", hi[1], 255), ("V max", hi[2], 255)]:
        cv2.createTrackbar(name, "tuner", val, mx, lambda _: None)

    while True:
        frame = cam.read()
        if frame is None:
            break
        g = lambda n: cv2.getTrackbarPos(n, "tuner")  # noqa: E731
        lo = (g("H min"), g("S min"), g("V min"))
        hi = (g("H max"), g("S max"), g("V max"))
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (7, 7), 0), cv2.COLOR_BGR2HSV)
        if lo[0] <= hi[0]:
            mask = cv2.inRange(hsv, np.array(lo), np.array(hi))
        else:
            mask = cv2.inRange(hsv, np.array(lo), np.array((179, hi[1], hi[2]))) | \
                   cv2.inRange(hsv, np.array((0, lo[1], lo[2])), np.array(hi))
        cv2.imshow("camera", frame)
        cv2.imshow("tuner", mask)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("s"):
            print(f"hsv_lower: tuple = {lo}\nhsv_upper: tuple = {hi}")
        if key == ord("q"):
            break
    cam.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
