#!/usr/bin/env python3
"""
robot_doctor.py -- step-by-step hardware diagnostics for the football robot.

Walks through every part of the robot, asks you what you see/measure, and
prints a diagnosis at the end.

    python3 robot_doctor.py              # full guided check (recommended)
    python3 robot_doctor.py --menu       # pick individual tests
    python3 robot_doctor.py --list       # show the pins being tested

BEFORE YOU START
  * Lift the wheels off the table (robot on a box/cup).
  * Battery switch ON, L298N red LED on.
  * ENA / ENB jumper caps REMOVED, Pi jumpers plugged in.
  * Have a multimeter ready (DC volts, 20V range).

Pins below match config.py / docs. Change them here if you wired differently.
Press Ctrl+C at any time: all pins are switched off safely.
"""
import argparse
import os
import sys
import time

# ---------------- PINS (BCM numbers) ----------------
PINS = {
    #  name : (BCM, physical pin, L298N pin)
    "ENA": (12, 32, "ENA"),
    "IN1": (5, 29, "IN1"),
    "IN2": (6, 31, "IN2"),
    "ENB": (13, 33, "ENB"),
    "IN3": (20, 38, "IN3"),
    "IN4": (21, 40, "IN4"),
}
TRIG, ECHO = 23, 24          # HC-SR04 (ECHO through 1k/2.2k divider)
CAMERA_TEST_IMAGE = "doctor_camera.jpg"
# Yellow ball HSV range (same as your config)
HSV_LOWER = (17, 120, 100)
HSV_UPPER = (32, 255, 255)
ARUCO_DICT = "DICT_4X4_50"

RESULTS = {}                 # test name -> True / False / None (skipped)

# ---------------- helpers ----------------
G, R, Y, B, X = "\033[92m", "\033[91m", "\033[93m", "\033[94m", "\033[0m"


def header(t):
    print(f"\n{B}{'=' * 60}\n  {t}\n{'=' * 60}{X}")


def ok(t):
    print(f"{G}  [PASS] {t}{X}")


def bad(t):
    print(f"{R}  [FAIL] {t}{X}")


def warn(t):
    print(f"{Y}  [!] {t}{X}")


def ask(q):
    """Ask a yes/no/skip question. Returns True, False or None."""
    while True:
        a = input(f"{Y}  ? {q} [y/n/s=skip]: {X}").strip().lower()
        if a in ("y", "yes"):
            return True
        if a in ("n", "no"):
            return False
        if a in ("s", "skip", ""):
            return None


def pause(msg="Press Enter to continue..."):
    input(f"  {msg}")


def record(name, value):
    RESULTS[name] = value
    if value is True:
        ok(name)
    elif value is False:
        bad(name)
    else:
        warn(f"{name}: skipped")


# ---------------- tests ----------------
def test_system():
    header("1. SYSTEM CHECK (software)")
    try:
        with open("/proc/device-tree/model") as f:
            print("  Board:", f.read().strip("\x00\n"))
    except OSError:
        warn("Not running on a Raspberry Pi? (no /proc/device-tree/model)")

    all_ok = True
    for mod, apt in [("gpiozero", "python3-gpiozero"), ("lgpio", "python3-lgpio"),
                     ("cv2", "python3-opencv"), ("picamera2", "python3-picamera2"),
                     ("numpy", "python3-numpy")]:
        try:
            __import__(mod)
            ok(f"import {mod}")
        except Exception as e:  # noqa: BLE001
            bad(f"import {mod}  ->  {e}")
            print(f"      fix: sudo apt install -y {apt}")
            all_ok = False
    try:
        from gpiozero import Device
        from gpiozero import DigitalOutputDevice
        d = DigitalOutputDevice(PINS["IN1"][0])
        print("  GPIO pin factory:", type(Device.pin_factory).__name__)
        d.close()
    except Exception as e:  # noqa: BLE001
        bad(f"Cannot open GPIO: {e}")
        print("      fix: sudo apt install -y python3-lgpio ; reboot ; don't run two robot scripts at once")
        all_ok = False
    record("Software & GPIO access", all_ok)


def test_pins_voltage():
    """Each Pi pin HIGH, one at a time -> measure 3.3V with multimeter."""
    header("2. PI GPIO PIN TEST (multimeter)")
    print("  Each pin will be set HIGH (3.3V) one at a time.")
    print("  Put the BLACK probe on L298N GND (or Pi GND pin 39).")
    print("  Put the RED probe on the L298N header pin named below")
    print("  (touch the metal of the jumper where it plugs onto the L298N).")
    print("  This checks the Pi pin AND the jumper wire at once.\n")
    from gpiozero import DigitalOutputDevice
    devs = {n: DigitalOutputDevice(p[0], initial_value=False) for n, p in PINS.items()}
    all_ok, any_tested = True, False
    try:
        for name, (bcm, phys, l298) in PINS.items():
            for d in devs.values():
                d.off()
            devs[name].on()
            print(f"\n  >> {name}: Pi GPIO{bcm} (pin {phys}) is now HIGH.")
            print(f"     Measure at L298N '{l298}' -> expect about 3.3V. All other pins ~0V.")
            r = ask(f"Did {l298} read about 3.3V?")
            devs[name].off()
            if r is not None:
                any_tested = True
            if r is False:
                all_ok = False
                bad(f"{name}: no 3.3V at the L298N")
                print(f"      -> check jumper is on Pi PHYSICAL pin {phys} and on L298N {l298}.")
                print("      -> measure directly on the Pi pin: 3.3V there but not at L298N = broken jumper.")
            RESULTS[f"Pin {name}"] = r
    finally:
        for d in devs.values():
            d.close()
    record("All control pins reach the L298N", all_ok if any_tested else None)


def _channel(name, en, a, b, label):
    """Drive one channel with plain on/off (no PWM) and ask what happens."""
    from gpiozero import DigitalOutputDevice
    E = DigitalOutputDevice(PINS[en][0])
    A = DigitalOutputDevice(PINS[a][0])
    Bp = DigitalOutputDevice(PINS[b][0])
    results = {}
    try:
        print(f"\n  -- {label}: {en}=HIGH, {a}=HIGH, {b}=LOW  (full speed, no PWM) for 6 s --")
        print(f"     Meanwhile measure ACROSS the two {label} output screws.")
        E.on(); A.on(); Bp.off()
        time.sleep(6)
        E.off(); A.off()
        results["spin_fwd"] = ask(f"Did the {name} motor spin?")
        results["volt_fwd"] = ask(f"Did the {label} outputs read about 3.5-4.5V (or -3.5..-4.5V)?")

        print(f"\n  -- reverse: {en}=HIGH, {a}=LOW, {b}=HIGH for 4 s --")
        E.on(); A.off(); Bp.on()
        time.sleep(4)
        E.off(); Bp.off()
        results["spin_rev"] = ask("Did it spin the OTHER way?")
    finally:
        for d in (E, A, Bp):
            d.off(); d.close()
    return results


def test_driver_channels():
    header("3. DRIVER + MOTOR TEST (no PWM, full power)")
    print("  Wheels lifted! ENA/ENB caps REMOVED, Pi jumpers on.")
    pause()
    for name, en, a, b, label in [("LEFT", "ENA", "IN1", "IN2", "OUT1-OUT2"),
                                  ("RIGHT", "ENB", "IN3", "IN4", "OUT3-OUT4")]:
        res = _channel(name, en, a, b, label)
        RESULTS[f"{name} spins"] = res["spin_fwd"]
        RESULTS[f"{name} output voltage"] = res["volt_fwd"]
        RESULTS[f"{name} reverses"] = res["spin_rev"]
        if res["spin_fwd"]:
            ok(f"{name} channel + motor work")
        elif res["volt_fwd"]:
            bad(f"{name}: driver outputs voltage but motor doesn't turn -> MOTOR/WIRES/SOLDER")
        elif res["volt_fwd"] is False:
            bad(f"{name}: no output voltage -> driver channel, its pins, power or GND")


def test_pwm():
    header("4. SPEED CONTROL (PWM) TEST")
    print("  Each motor ramps 30% -> 100%. It should start slow and get faster.")
    pause()
    from gpiozero import Motor
    for name, (a, b, en) in {"LEFT": ("IN1", "IN2", "ENA"), "RIGHT": ("IN3", "IN4", "ENB")}.items():
        m = Motor(forward=PINS[a][0], backward=PINS[b][0], enable=PINS[en][0], pwm=True)
        try:
            print(f"\n  {name}:", end="", flush=True)
            for s in (0.3, 0.5, 0.7, 1.0):
                print(f" {int(s * 100)}%", end="", flush=True)
                m.forward(s)
                time.sleep(1.5)
            print()
            m.stop()
        finally:
            m.close()
        r = ask(f"Did {name} speed up? (no movement at 30-50% but OK at 100% = weak batteries, still OK)")
        RESULTS[f"{name} PWM speed"] = r


def test_direction():
    header("5. DIRECTION CHECK (which way is forward?)")
    print("  Both wheels will spin 'forward' for 3 s.")
    print("  Forward = the direction the robot should drive (camera side).")
    pause()
    from gpiozero import Motor
    L = Motor(forward=PINS["IN1"][0], backward=PINS["IN2"][0], enable=PINS["ENA"][0])
    Rm = Motor(forward=PINS["IN3"][0], backward=PINS["IN4"][0], enable=PINS["ENB"][0])
    try:
        L.forward(1.0); Rm.forward(1.0)
        time.sleep(3)
    finally:
        L.stop(); Rm.stop(); L.close(); Rm.close()
    lf = ask("Did the LEFT wheel spin forward?")
    rf = ask("Did the RIGHT wheel spin forward?")
    if lf is False:
        warn("LEFT backwards -> swap its 2 wires in OUT1/OUT2, or set invert_left = True")
    if rf is False:
        warn("RIGHT backwards -> swap its 2 wires in OUT3/OUT4, or set invert_right = True")
    record("Wheel directions correct", None if None in (lf, rf) else (lf and rf))


def test_ultrasonic():
    header("6. ULTRASONIC SENSOR (HC-SR04)")
    try:
        from gpiozero import DistanceSensor
        s = DistanceSensor(echo=ECHO, trigger=TRIG, max_distance=2.0)
    except Exception as e:  # noqa: BLE001
        bad(f"Cannot open sensor: {e}")
        record("Ultrasonic", False)
        return
    print("  Move your hand toward and away from the sensor for 6 seconds...")
    vals = []
    try:
        t0 = time.time()
        while time.time() - t0 < 6:
            d = s.distance * 100
            vals.append(d)
            print(f"\r  distance: {d:6.1f} cm   ", end="", flush=True)
            time.sleep(0.2)
        print()
    finally:
        s.close()
    spread = max(vals) - min(vals) if vals else 0
    if not vals or spread < 3:
        bad(f"Readings don't change (stuck at ~{vals[-1] if vals else 0:.0f} cm)")
        print("      -> 0 cm or 200 cm constantly: check TRIG=pin 16, ECHO divider -> pin 18, VCC=5V, GND")
        print("      -> 1k must be on the ECHO side, 2.2k to GND")
        record("Ultrasonic", False)
    else:
        record(f"Ultrasonic (range seen {min(vals):.0f}-{max(vals):.0f} cm)", True)
        RESULTS["Ultrasonic"] = True


def test_camera():
    header("7. CAMERA + BALL + MARKER DETECTION")
    try:
        import cv2
        import numpy as np
        from picamera2 import Picamera2
    except Exception as e:  # noqa: BLE001
        bad(f"Import failed: {e}")
        record("Camera", False)
        return
    try:
        cam = Picamera2()
        cam.configure(cam.create_still_configuration(main={"size": (640, 480), "format": "RGB888"}))
        cam.start()
        time.sleep(1.5)  # let exposure settle
        frame = cam.capture_array()
        cam.stop(); cam.close()
    except Exception as e:  # noqa: BLE001
        bad(f"Camera error: {e}")
        print("      -> power off, reseat the ribbon cable (contacts facing correctly), check `rpicam-hello`")
        record("Camera", False)
        return

    bright = float(frame.mean())
    print(f"  Frame captured {frame.shape[1]}x{frame.shape[0]}, mean brightness {bright:.0f}/255")
    if bright < 15:
        warn("Image almost black -> lens cap? camera facing a dark surface?")
    record("Camera captures images", True)

    # Ball
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (7, 7), 0), cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(HSV_LOWER), np.array(HSV_UPPER))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = frame.copy()
    if cnts:
        c = max(cnts, key=cv2.contourArea)
        (x, y), r = cv2.minEnclosingCircle(c)
        if r > 10:
            cv2.circle(out, (int(x), int(y)), int(r), (0, 255, 0), 3)
            ok(f"Ball found at x={int(x)}, radius {int(r)} px")
            RESULTS["Ball detected"] = True
        else:
            warn("Only tiny yellow blobs -> put the ball in view and re-run, or tune HSV")
            RESULTS["Ball detected"] = None
    else:
        warn("No ball in view (put the yellow ball in front of the camera and re-run)")
        RESULTS["Ball detected"] = None

    # Marker
    try:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, ARUCO_DICT)),
                                      cv2.aruco.DetectorParameters())
        corners, ids, _ = det.detectMarkers(gray)
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(out, corners, ids)
            ok(f"Marker(s) found: ids {ids.flatten().tolist()}")
            RESULTS["Marker detected"] = True
        else:
            warn("No marker in view (hold the printed marker in front of the camera and re-run)")
            RESULTS["Marker detected"] = None
    except AttributeError:
        bad("cv2.aruco missing -> sudo apt install python3-opencv (version 4.7+)")
        RESULTS["Marker detected"] = False

    cv2.imwrite(CAMERA_TEST_IMAGE, out)
    cv2.imwrite("doctor_ball_mask.jpg", mask)
    print(f"  Saved {CAMERA_TEST_IMAGE} and doctor_ball_mask.jpg: open them to see what the robot sees.")


# ---------------- diagnosis ----------------
def diagnose():
    header("SUMMARY")
    for k, v in RESULTS.items():
        mark = f"{G}PASS{X}" if v is True else f"{R}FAIL{X}" if v is False else f"{Y}----{X}"
        print(f"  {mark}  {k}")

    header("DIAGNOSIS")
    found = False

    def tip(t):
        nonlocal found
        found = True
        print(f"  {R}->{X} {t}")

    if RESULTS.get("Software & GPIO access") is False:
        tip("Software problem first: install the missing packages shown in test 1, then reboot.")
    pins_bad = [n for n in PINS if RESULTS.get(f"Pin {n}") is False]
    if pins_bad:
        tip(f"Pins not reaching the L298N: {', '.join(pins_bad)}. Re-seat / replace those jumpers, "
            "check the physical pin numbers.")
    for side, en_pins, out in [("LEFT", ("ENA", "IN1", "IN2"), "OUT1/OUT2"),
                               ("RIGHT", ("ENB", "IN3", "IN4"), "OUT3/OUT4")]:
        spins = RESULTS.get(f"{side} spins")
        volt = RESULTS.get(f"{side} output voltage")
        pins_ok = all(RESULTS.get(f"Pin {p}") is not False for p in en_pins)
        if spins is False and volt is True:
            tip(f"{side}: driver works but motor doesn't -> motor wires loose in {out}, "
                "broken solder joint on the motor tabs, or dead motor. Test the motor straight on the battery.")
        elif spins is False and volt is False and pins_ok:
            tip(f"{side}: pins arrive but no output -> check (1) Pi GND (pin 39) is in the L298N GND screw, "
                "(2) battery reads ~5.5V at +12V/GND WHILE testing, (3) 5V-EN jumper present, "
                f"(4) {en_pins[0]} cap removed. If all OK, that driver channel is faulty.")
        elif spins is False and volt is False:
            tip(f"{side}: control pins not arriving; fix those wires first (see above).")
    if RESULTS.get("LEFT spins") is False and RESULTS.get("RIGHT spins") is False \
            and RESULTS.get("LEFT output voltage") is False and RESULTS.get("RIGHT output voltage") is False:
        tip("BOTH sides dead -> most likely: missing shared GND, battery not connected/switched, "
            "or the L298N has no power (LED off). Check those before blaming the driver.")
    for side in ("LEFT", "RIGHT"):
        if RESULTS.get(f"{side} spins") and RESULTS.get(f"{side} PWM speed") is False:
            tip(f"{side}: works at full power but not with speed control -> {('ENA' if side == 'LEFT' else 'ENB')} "
                "wire bad, or batteries too weak for slow speeds (raise min_effective in config).")
        if RESULTS.get(f"{side} spins") and RESULTS.get(f"{side} reverses") is False:
            tip(f"{side}: only spins one way -> one of its IN wires is loose/on the wrong pin.")
    if RESULTS.get("Ultrasonic") is False:
        tip("Ultrasonic: check TRIG -> pin 16, ECHO -> 1k -> pin 18 with 2.2k from pin 18 to GND, VCC 5V, GND.")
    if RESULTS.get("Camera captures images") is False:
        tip("Camera: power off, reseat the ribbon (Pi 5 needs the narrow 22-pin end at the Pi), run rpicam-hello.")
    if not found:
        print(f"  {G}No hardware faults found. Run the robot with: python3 football_robot.py --start-paused{X}")


# ---------------- main ----------------
TESTS = [
    ("System / software", test_system),
    ("Pi pins reach L298N (multimeter)", test_pins_voltage),
    ("Driver + motors (full power)", test_driver_channels),
    ("Speed control (PWM)", test_pwm),
    ("Wheel direction", test_direction),
    ("Ultrasonic sensor", test_ultrasonic),
    ("Camera + ball + marker", test_camera),
]


def main():
    ap = argparse.ArgumentParser(description="Football robot hardware doctor")
    ap.add_argument("--menu", action="store_true", help="choose tests one by one")
    ap.add_argument("--list", action="store_true", help="print pin map and exit")
    args = ap.parse_args()

    if args.list:
        print("Name  BCM  Physical  L298N")
        for n, (bcm, phys, l2) in PINS.items():
            print(f"{n:5} {bcm:4} {phys:9} {l2}")
        print(f"TRIG  {TRIG:4} {16:9} HC-SR04 TRIG\nECHO  {ECHO:4} {18:9} HC-SR04 ECHO (via divider)")
        return

    print(__doc__.split("Pins below")[0])
    try:
        if args.menu:
            while True:
                print()
                for i, (name, _) in enumerate(TESTS, 1):
                    print(f"  {i}. {name}")
                print("  d. Diagnosis    q. Quit")
                c = input("  Choose: ").strip().lower()
                if c == "q":
                    break
                if c == "d":
                    diagnose()
                elif c.isdigit() and 1 <= int(c) <= len(TESTS):
                    TESTS[int(c) - 1][1]()
        else:
            pause("Ready? Wheels lifted, battery ON. Press Enter to start...")
            for _, fn in TESTS:
                fn()
            diagnose()
    except KeyboardInterrupt:
        print("\n  Stopped by user.")
        if RESULTS:
            diagnose()
    finally:
        # make sure every motor pin is LOW on exit
        try:
            from gpiozero import DigitalOutputDevice
            for bcm, _, _ in PINS.values():
                d = DigitalOutputDevice(bcm, initial_value=False)
                d.close()
        except Exception:  # noqa: BLE001
            pass
        print("  All motor pins off. Bye.")


if __name__ == "__main__":
    sys.exit(main())
