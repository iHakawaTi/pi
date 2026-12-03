# Hardware Guide: Parts, Power, Wiring, Assembly

Base: **Mikroelectron ME-9455 "Arduino 2WD Robot Kit"** + Raspberry Pi 5 + Pi Camera.
See `wiring_diagram.svg` (open it in any browser) for the full picture.

---

## 1. Parts list

### ✅ You already have
| Part | Notes |
|---|---|
| Raspberry Pi 5 (8 GB) | The robot's brain: vision and control |
| Pi Camera | Check which model you have (affects the cable, see below) |

### ✅ Comes in the ME-9455 kit
| Part | Used? | Purpose |
|---|---|---|
| 2WD chassis, 2 DC gear motors, 2 wheels | ✅ | The robot base |
| L298N dual H-bridge motor driver | ✅ | Lets the Pi drive the motors |
| HC-SR04 ultrasonic sensor + bracket | ✅ | Obstacle safety while searching |
| Jumper wires (10 M-F, 10 M-M) | ✅ | Connections |
| 170-point mini breadboard | ✅ | For the voltage divider |
| Arduino UNO + USB cable | ❌ | Not needed: the Pi does everything |
| 2× TCRT5000 IR sensors | ⭕ optional | Could detect "ball touching bumper" later |

> The product page doesn't list the chassis details. These kits *usually* also contain a
> caster wheel, a 4×AA battery holder, an on/off switch, screws and encoder discs.
> **Open the box and check** before buying the extras below.

### 🛒 Need to get
| Part | Qty | Why | Approx. |
|---|---|---|---|
| **USB-C power bank, 5V / 3A or more** (PD) + short USB-C cable | 1 | Powers the Pi. The Pi 5 needs a lot of current, so cheap 2A banks cause reboots | Must have |
| **Motor battery**: 2× 18650 Li-ion + 2-cell holder (7.4V) | 1 set | Motor power. Better than 4×AA because the L298N wastes ~2V | Recommended |
| ...or 4× AA batteries (if the kit has the holder) | 4 | Works, but the robot will be slower | Alternative |
| **Female-to-female jumper wires** | ~10 | Pi pins and L298N pins are both male; the kit has no F-F | Must have |
| **Resistors 1 kΩ and 2 kΩ** (or 2× 1 kΩ in series for the 2 kΩ) | 1 each | Voltage divider for the ultrasonic ECHO pin | Must have |
| **Raspberry Pi 5 camera cable** (22-pin to 15-pin, 200 mm or longer) | 1 | The Pi 5 has a *smaller* camera connector than older Pis. Only needed if your camera came with the old wide cable | Check |
| Raspberry Pi 5 Active Cooler | 1 | Continuous vision work makes the Pi 5 throttle without it | Recommended |
| microSD card, 32 GB+ (Raspberry Pi OS 64-bit) | 1 | Probably already have | — |
| M2.5 standoffs/screws, zip ties, double-sided tape | some | Mounting the Pi, camera, power bank | — |
| **A brightly colored ball** (orange, ~8–12 cm) | 1 | Color detection works best with a color that isn't anywhere else in the room | Must have |
| Printed ArUco marker (`python tools/make_marker.py`) on cardboard | 1 | The target | Free |
| Cardboard / foam board | — | Front bumper ("ball scoop") and camera mount | Free |

---

## 2. Power: the most important part

Use **two separate power sources**:

```
 USB-C power bank ──────────────► Raspberry Pi 5   (logic + camera)
 18650 / AA pack ──► switch ────► L298N +12V       (motors only)
                                  L298N GND ◄──┬── battery −
                                               └── Pi GND  (shared ground!)
```

- **Never** power the Pi from the L298N's 5V output. Its regulator is far too weak for a Pi 5.
- **Never** power the motors from the Pi's 5V pin.
- The grounds **must** be connected (Pi GND to L298N GND), or the direction and speed signals won't work.
- Leave the L298N's **5V-EN jumper ON** (it powers the chip's own logic from the battery when the battery is under 12V).
- With a power bank, the Pi 5 may warn about a power supply that "can't supply 5A". That's fine: it limits USB current, and we don't use USB devices.

---

## 3. Wiring tables

### Raspberry Pi 5 → L298N
| Pi (BCM) | Physical pin | L298N | Wire |
|---|---|---|---|
| GPIO12 | 32 | **ENA** (remove its jumper) | F-F |
| GPIO5 | 29 | IN1 | F-F |
| GPIO6 | 31 | IN2 | F-F |
| GPIO13 | 33 | **ENB** (remove its jumper) | F-F |
| GPIO20 | 38 | IN3 | F-F |
| GPIO21 | 40 | IN4 | F-F |
| GND | 39 | GND (screw terminal, shared with battery −) | M-F into terminal |

### L298N → motors and battery
| L298N terminal | Connect to |
|---|---|
| OUT1, OUT2 | Left motor (2 wires) |
| OUT3, OUT4 | Right motor (2 wires) |
| +12V | Battery + (through the on/off switch) |
| GND | Battery − **and** Pi GND |
| 5V | Leave unconnected |

### Raspberry Pi 5 → HC-SR04 (via breadboard)
| HC-SR04 | Connect to |
|---|---|
| VCC | Pi 5V (pin 2) |
| TRIG | Pi GPIO23 (pin 16), direct |
| ECHO | **1 kΩ resistor** → node → Pi GPIO24 (pin 18). The node also goes through a **2 kΩ resistor** to GND |
| GND | Pi GND (pin 6) |

The divider output is 5V × 2k / (1k + 2k) ≈ 3.3V, which is safe for the Pi.

### Camera
Connect the ribbon to either camera port (CAM/DISP 0) on the Pi 5. The contacts face the
direction shown on the board. **Power off the Pi first.**

> All the pin numbers above are the defaults in `config.py`. If you wire differently, just change them there.

---

## 4. Assembly order

1. **Chassis:** assemble the kit base: motors, wheels, caster. Solder or crimp wires to the motors if they don't come with them.
2. **Bottom layer:** motor battery pack + switch, and the L298N close to the motors.
3. **Top layer:** Raspberry Pi 5 (on standoffs), power bank strapped down with Velcro or zip ties. Keep the mini breadboard near the Pi.
4. **Camera:** front center, about 10–15 cm high, **tilted down ~15–20°** so it sees the ball near the bumper *and* the target farther away. A cardboard or 3D-printed bracket works.
5. **Front bumper:** a cardboard or foam "U" shape, about the ball's width, so the ball doesn't slide off when pushing.
6. **Ultrasonic sensor:** mount it on its bracket *above* the ball's height (so it sees walls, not the ball).
7. **Wiring:** follow the tables. Double-check GND and the ECHO divider before powering on.
8. **Cable management:** zip-tie everything clear of the wheels.

---

## 5. First power-on checklist

1. Pi on, **motor battery switch OFF**. SSH in and run `python -m pytest -q`.
2. Camera test: `rpicam-hello` (should show an image).
3. Ultrasonic test:
   `python -c "from gpiozero import DistanceSensor as D; import time; s=D(echo=24,trigger=23); [print(round(s.distance*100),'cm') or time.sleep(0.3) for _ in range(20)]"`
4. **Lift the wheels off the ground**, motor switch ON, `python main.py --start-paused`, press **P**.
   - Show it the ball, slightly to the right → the left wheel should spin faster (robot turns right).
   - Wheel spinning backward? Set `invert_left` / `invert_right` in `config.py`.
5. Put it on the floor and tune (see the README's tuning order).

---

## 6. Optional upgrades (from parts you already have)

- **TCRT5000 "ball possession" sensor:** mount one IR sensor in the bumper facing forward. Its digital output goes LOW when the ball is touching it, which confirms the robot actually has the ball before shooting. Its VCC can be 3.3V, so it connects directly to a GPIO.
- **Arduino UNO as motor co-processor:** not needed now. Only worth it if you later add wheel encoders and want precise speed control.
