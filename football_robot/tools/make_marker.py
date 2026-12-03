"""
Generate the ArUco marker used as the shooting target. Print it, tape it to
the goal (or have your playmate hold it), and set marker_size_m in config.py
to the printed side length.

    python tools/make_marker.py               # marker id 0 -> marker_0.png
    python tools/make_marker.py --id 3
"""
import argparse
import os
import sys

import cv2

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from config import CONFIG  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--id", type=int, default=CONFIG.target.marker_id if CONFIG.target.marker_id >= 0 else 0)
    ap.add_argument("--px", type=int, default=600)
    args = ap.parse_args()

    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, CONFIG.target.aruco_dict))
    img = cv2.aruco.generateImageMarker(dictionary, args.id, args.px)
    img = cv2.copyMakeBorder(img, 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=255)  # white quiet zone
    out = f"marker_{args.id}.png"
    cv2.imwrite(out, img)
    print(f"Saved {out} ({CONFIG.target.aruco_dict}, id {args.id})")


if __name__ == "__main__":
    main()
