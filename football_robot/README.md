# ⚽ Football Robot (Raspberry Pi 5 + Pi Camera)

A two-wheel robot that finds the ball, gets behind it, and pushes it toward a target.

**Behavior (V2):**

| State | What the robot does |
|---|---|
| `SEARCH` | Spins in place (toward where it last saw the ball) until the ball is found |
| `APPROACH` | Drives to the ball, keeping it centered (PID steering) |
| `ALIGN` | Circles the ball until the **target marker is directly behind it** in the image |
| `SHOOT` | Drives straight through the ball for ~1 s, then goes back to searching |

The target is a printed **ArUco marker** (on the goal, or held by your playmate). In V3 this can be swapped for a person detector.

## Project layout

```
config.py              <- every pin, color, speed, threshold (edit this, not the code)
main.py                <- main loop: camera -> detect -> controller -> motors
controller.py          <- state machine (no hardware deps, unit-tested)
pid.py
camera.py              <- PiCamera (Picamera2) | OpenCVCamera (webcam / video file)
motors.py              <- L298NMotors (gpiozero) | MockMotors
sensors.py             <- HC-SR04 ultrasonic (obstacle safety while searching)
docs/HARDWARE.md       <- parts list, power, wiring, assembly
docs/wiring_diagram.svg
vision/ball_detector.py    <- HSV color detector | YOLO detector (same interface)
vision/target_detector.py  <- ArUco marker detector
debug_view.py          <- on-screen overlay (state, detections, wheel bars)
tools/hsv_tuner.py     <- sliders to find your ball's color range
tools/make_marker.py   <- generates the target marker PNG
tests/test_basics.py   <- runs with no hardware: python -m pytest -q
```

## Run it now on your laptop (no hardware needed)

```bash
pip install -r requirements.txt
python tools/make_marker.py          # print marker_0.png, or show it on your phone
python tools/hsv_tuner.py            # tune the color of YOUR ball, paste values into config.py
python main.py --sim                 # webcam + fake motors
```

Hold the ball in front of the webcam and watch the state and the L/R wheel bars change.
Move the marker behind the ball and you'll see `ALIGN` switch to `SHOOT` once they line up.
Keys: **Q** quit · **P** pause motors · **M** show the color mask.

To use YOLO instead of color detection: `pip install ultralytics`, then `python main.py --sim --detector yolo`.

## On the Raspberry Pi

```bash
sudo apt install python3-picamera2 python3-gpiozero python3-lgpio python3-opencv
python main.py --start-paused        # start with motors off, press P when ready
python main.py --no-display          # headless (over SSH)
```

> 🔧 **Full parts list, power setup, wiring tables and assembly steps for the ME-9455 2WD kit:
> [`docs/HARDWARE.md`](docs/HARDWARE.md)** · diagram: [`docs/wiring_diagram.svg`](docs/wiring_diagram.svg)

### L298N wiring, quick reference (default pins in `config.py`, BCM numbering)

| L298N | Pi GPIO | | L298N | Pi GPIO |
|---|---|---|---|---|
| ENA | GPIO12 (PWM) | | ENB | GPIO13 (PWM) |
| IN1 | GPIO5 | | IN3 | GPIO20 |
| IN2 | GPIO6 | | IN4 | GPIO21 |
| GND | Pi GND (**must be shared**) | | 12V | battery + |

⚠️ Remove the ENA/ENB jumpers so the Pi controls speed. Never power the motors from the Pi's 5V pin; use a separate battery.

### First-time hardware checklist
1. Wheels up off the table, `python main.py --start-paused`, press P. If a wheel spins backward, set `invert_left` / `invert_right`.
2. If the robot turns away from the ball, swap that side's motor wires (or the invert flag).
3. Lower `min_effective` until the wheels barely turn at small commands; that's your deadband.
4. Measure the real ball and marker sizes into `diameter_m` / `marker_size_m` so the distances are right.
5. Tune the order: `approach_speed` → `steer_kp` → `near_distance_m` → `orbit_*` → `align_tolerance`.

## Where to extend

- **V3 playmate detection:** add `vision/person_detector.py` returning a `Detection`, and pass it to the controller as the target.
- **Ball possession:** add a TCRT5000 IR sensor in the bumper and only enter `SHOOT` when it sees the ball.
- **Kicker:** add a servo in `motors.py` and trigger it at the start of `SHOOT`.
