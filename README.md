# ⚽ Football Robot (Raspberry Pi 5 + Pi Camera)

A two-wheel robot that finds a ball with computer vision, gets behind it, and shoots it toward a target marker. Runs on a Raspberry Pi 5 with a Pi Camera and an L298N motor driver, and also runs on a laptop with a webcam and simulated motors.

![Wiring diagram](football_robot/docs/wiring_diagram.png)

## How it works

| State | What the robot does |
|---|---|
| `SEARCH` | Spins in place until the ball is seen |
| `APPROACH` | Drives to the ball, keeping it centred with PID steering |
| `ALIGN` | Orbits the ball until the ArUco target marker is directly behind it |
| `SHOOT` | Drives straight through the ball, then searches again |

- **Vision:** HSV colour ball detection (or YOLO through the same interface) and ArUco marker detection with OpenCV
- **Control:** a state machine with no hardware dependencies, so it is unit-tested on a laptop
- **Safety:** HC-SR04 ultrasonic sensor stops the robot near obstacles while searching

## What's in this repo

| Path | What it is |
|---|---|
| [`football_robot/`](football_robot/) | The main, modular version: camera, vision, controller, motors, tools and tests. **Start here.** Full guide in its [README](football_robot/README.md). |
| [`football_robot.py`](football_robot.py) | The same robot in one file using GPIO Zero, for quick copying onto a Pi. |
| [`robot_doctor.py`](robot_doctor.py) | Step-by-step hardware diagnostics: walks through motors, driver and sensor wiring and prints a diagnosis. |

## Quick start (laptop, no hardware)

```bash
cd football_robot
pip install -r requirements.txt
python tools/make_marker.py      # print the target marker, or show it on your phone
python main.py --sim             # webcam + simulated motors
python -m pytest -q              # tests, no hardware needed
```

On the Pi, see the [hardware guide](football_robot/docs/HARDWARE.md) for parts, power and wiring.

## Stack

Python · OpenCV (colour detection, ArUco) · optional YOLO (Ultralytics) · Picamera2 · GPIO Zero · PID control · pytest
