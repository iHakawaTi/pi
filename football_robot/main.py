"""
Football robot -- main loop.

On a laptop (webcam + fake motors):   python main.py --sim
With a recorded video:                 python main.py --sim --video ball.mp4
On the Raspberry Pi (real hardware):   python main.py
On the Pi without a monitor:           python main.py --no-display

Keys (when the window is shown):  Q = quit   P = pause/resume motors   M = show colour mask
"""
import argparse
import time

import cv2

from config import CONFIG
from camera import open_camera
from motors import make_motors
from controller import Controller, Command, State
from sensors import make_ultrasonic
from vision.ball_detector import make_ball_detector
from vision.target_detector import ArucoTargetDetector
import debug_view


def parse_args():
    p = argparse.ArgumentParser(description="Football robot")
    p.add_argument("--sim", action="store_true", help="webcam + mock motors (no Pi hardware)")
    p.add_argument("--video", help="use a video file instead of a camera")
    p.add_argument("--detector", choices=["hsv", "yolo"], help="override ball detector")
    p.add_argument("--no-display", action="store_true", help="run headless")
    p.add_argument("--verbose", action="store_true", help="print motor commands")
    p.add_argument("--start-paused", action="store_true", help="start with motors disabled")
    return p.parse_args()


def main():
    args = parse_args()
    cfg = CONFIG
    if args.detector:
        cfg.ball.detector = args.detector

    camera = open_camera(cfg.camera, sim=args.sim or bool(args.video), video=args.video)
    motors = make_motors(cfg.motors, sim=args.sim or bool(args.video), verbose=args.verbose)
    ball_detector = make_ball_detector(cfg.ball, cfg.camera)
    target_detector = ArucoTargetDetector(cfg.target, cfg.camera)
    controller = Controller(cfg.control)
    ultrasonic = make_ultrasonic(cfg.ultrasonic, sim=args.sim or bool(args.video))

    paused = args.start_paused
    show_mask = False
    fps, last_t = 0.0, time.monotonic()
    period = 1.0 / cfg.control.loop_hz
    mode = "VIDEO" if args.video else ("SIM" if args.sim else "ROBOT")
    print(f"Running ({mode}, detector={cfg.ball.detector}). Ctrl+C to stop.", flush=True)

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
            # (Only in SEARCH, because when approaching, the sensor would see the ball itself.)
            if ultrasonic is not None and cmd.state == State.SEARCH:
                d = ultrasonic.distance_cm()
                if d is not None and d < cfg.ultrasonic.obstacle_cm:
                    cmd = Command(-0.4, -0.1, cmd.state, f"obstacle {d:.0f}cm!")

            if paused:
                motors.stop()
                cmd = Command(0.0, 0.0, cmd.state, cmd.note)
            else:
                motors.drive(cmd.left, cmd.right)

            dt = now - last_t
            last_t = now
            fps = 0.9 * fps + 0.1 * (1 / dt if dt > 0 else 0)

            if not args.no_display:
                view = debug_view.draw(frame, ball, target, target_detector.last_corners, cmd, fps, paused)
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

            # hold a steady loop rate (camera may already be the bottleneck)
            sleep = period - (time.monotonic() - loop_start)
            if sleep > 0:
                time.sleep(sleep)
    except KeyboardInterrupt:
        pass
    finally:
        motors.close()  # ALWAYS stop the motors on exit
        if ultrasonic is not None:
            ultrasonic.close()
        camera.release()
        cv2.destroyAllWindows()
        print("Stopped.")


if __name__ == "__main__":
    main()
