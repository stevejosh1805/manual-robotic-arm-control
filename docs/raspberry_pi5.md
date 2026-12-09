# Raspberry Pi 5 control (no ESP32)

The Pi 5 drives the PCA9685 directly over I2C and runs `raspi/arm_pi.py`. That program
has the same speed-limited motion loop and the same command protocol as the ESP32 firmware,
so you can drive the arm from:

* **a phone or laptop browser** at `http://<pi-address>:8080` over Wi-Fi (the same page as the GitHub Pages one)
* **the desktop GUI / CLI** using the port `socket://<pi-address>:5000`
* **the Pi's own terminal** by typing commands
* **6 potentiometers** through two ADS1115 ADCs, if you want (the Pi has no analog inputs)

```
 Phone / laptop ──Wi-Fi──► Raspberry Pi 5 ──I2C──► PCA9685 ──PWM──► 6 servos
                            (arm_pi.py)       │        ▲
                                    ADS1115 ×2┘        │ V+
                                   (optional pots)     │
                              5–6 V, ≥5 A servo supply ┘
```

> Still have the ESP32? You can also leave it in place and use the Pi only as a USB host:
> `python3 host/arm_cli.py --port /dev/ttyUSB0` (or `/dev/ttyACM0`). This page covers the direct setup.

## Wiring

Pi 5 40-pin header → PCA9685:

| Pi 5 pin | Signal | PCA9685 |
|----------|--------|---------|
| 1  | 3V3            | VCC (logic only) |
| 3  | GPIO2 / SDA1   | SDA |
| 5  | GPIO3 / SCL1   | SCL |
| 6  | GND            | GND |
| –  | –              | OE: leave unconnected |

Servo power goes to the PCA9685 **V+ / GND screw terminal** from a separate 5–6 V, ≥5 A supply,
exactly as in [wiring.md](wiring.md). Servo channels 0–5 are the same.

* **Common ground:** Pi GND, PCA9685 GND and the servo supply's negative must be connected.
* **Never** power servos from the Pi's 5 V pins. The Pi 5 needs its own 5 V / 5 A USB-C supply
  (the official 27 W one); a sagging supply makes it throttle or reboot when the servos move.
* The PCA9685 board's own pull-ups (and the Pi's) are enough. Keep the I2C wires short (< 30 cm).

### Optional potentiometer box

Two ADS1115 modules on the same I2C wires, powered from **3V3** (not 5 V, so the inputs stay within the Pi's levels):

| ADS1115 | ADDR pin | Address | Inputs |
|---------|----------|---------|--------|
| #1 | GND | 0x48 | A0 waist · A1 shoulder · A2 elbow · A3 wrist roll |
| #2 | VDD | 0x49 | A0 wrist pitch · A1 gripper |

Each 10 kΩ pot: outer legs to 3V3 and GND, wiper to its ADS1115 input. Start with `--pots`.

## Set up the Pi

Raspberry Pi OS (Bookworm, 64-bit) on the Pi 5:

```bash
sudo raspi-config nonint do_i2c 0
```

```bash
sudo apt install -y i2c-tools python3-smbus2 python3-serial git
```

If `python3-smbus2` is not found, `python3-smbus` works too (`arm_pi.py` uses either).

```bash
i2cdetect -y 1
```

You should see `40` (the PCA9685; `70` is its all-call address) and, with pots, `48` and `49`.
Nothing at all → check SDA/SCL are not swapped and that GND is shared.
`Permission denied` → `sudo usermod -aG i2c $USER`, then log out and back in.

Get the code onto the Pi:

```bash
git clone https://github.com/stevejosh1805/manual-robotic-arm-control.git
```

## Run

```bash
cd manual-robotic-arm-control/raspi
```

```bash
python3 arm_pi.py
```

The servos move to HOME one by one (keep clear), then:

```
TCP commands : 0.0.0.0:5000  (GUI/CLI port: socket://<pi>:5000)
Web page     : http://<pi>:8080/
READY 6DOF-ARM (raspberry-pi)
POS 90.0,90.0,90.0,90.0,90.0,180.0 MODE SERIAL SPEED 90 EN 1
>
```

Type commands straight away (`SPEED 30`, `J 0 45`, `HOME`, `?`, `OFF`, `quit`). Find the
Pi's address with `hostname -I`.

| Option | Meaning |
|--------|---------|
| `--sim` | no hardware. Runs on any computer, to try the web page / GUI |
| `--pots` | enable `MODE POT` with the two ADS1115s |
| `--bind 127.0.0.1` | accept connections from this Pi only |
| `--web-port 0` / `--tcp-port 0` | turn that server off |
| `--addr 0x41` | PCA9685 at another address |
| `--release-on-exit` | cut servo power when the program stops (the arm will drop) |
| `--no-console` | don't read the terminal (used by the systemd service) |

### From a phone or laptop

Open `http://<pi-address>:8080` (for example `http://raspberrypi.local:8080`) in any browser.
The page detects the Pi and connects by itself. Sliders, keyboard jogging, STOP, teach & playback
and the console all work as with USB. Web Serial is not needed, so phones and Firefox work too.

### Desktop GUI / CLI

On the Pi desktop or on another computer on the same network (`pip install pyserial` there):

```bash
python3 host/arm_gui.py
```

Choose or type the port `socket://raspberrypi.local:5000` (or `socket://<ip>:5000`) → **Connect**.

```bash
python3 host/arm_cli.py --port socket://raspberrypi.local:5000
```

### Start at boot

Edit `User=` and the paths in `raspi/arm-pi.service`, then:

```bash
sudo cp raspi/arm-pi.service /etc/systemd/system/
```

```bash
sudo systemctl daemon-reload && sudo systemctl enable --now arm-pi
```

```bash
journalctl -u arm-pi -f
```

## Calibration

Calibrate while the arm is running: type the commands below at the `>` prompt of `arm_pi.py`
(or in the web page's **Console** box). Each change applies at once. **`CAL SAVE`** writes everything
to `raspi/calibration.json`, which is loaded at every start. Nothing in the code needs editing.

| Command | What it does |
|---------|--------------|
| `CAL` | show every joint's calibration |
| `CAL <i> TRIM <deg>` | shift a joint's whole range by a few degrees |
| `CAL <i> INVERT` | reverse a joint's direction |
| `US <i> <us>` | send a raw pulse width (µs) to one joint, to find its real end points |
| `CAL <i> MIN [us]` / `CAL <i> MAX [us]` | pulse width for 0° / 180° (no value = the last `US` pulse) |
| `CAL <i> LO <deg>` / `CAL <i> HI <deg>` | software limits: the joint never goes past these |
| `CAL <i> HOME [deg]` | home angle (no value = where the joint is now) |
| `CAL SAVE` / `CAL RESET` | keep the changes / go back to the defaults |

Joint numbers: **0** waist · **1** shoulder · **2** elbow · **3** wrist roll · **4** wrist pitch · **5** gripper.

**Before you start:** `SPEED 30`, keep a hand near the power switch, and calibrate one joint at a time.
If a servo buzzes or strains, it is pushing against a stop: move it back straight away.

### Symptom → fix

| What you see | Fix |
|--------------|-----|
| Joint moves the **wrong way** (slider right, arm goes left) | `J <i> 90`, then `CAL <i> INVERT` |
| At `HOME` a joint is **a few degrees off** (shoulder not vertical, waist not straight ahead) | `CAL <i> TRIM 5` or `TRIM -5`, repeat until it looks right |
| Off by **more than ~20°** | the horn is on the wrong spline: `J <i> 90`, take the horn off, refit it in the home position, then TRIM |
| **Buzzes / strains at one end**, or moves **less than 180°** | find the real end points (below) |
| Arm **hits the table, the base or itself** | lower `HI` / raise `LO` for that joint |
| **Gripper** doesn't close on the part, or stalls and gets hot | `CAL 5 LO <angle>` that just closes on the part |
| **Every** joint is off by the same ratio | change `PCA9685_OSC_HZ` at the top of `arm_pi.py` (25–27 MHz) |

### 1. Direction and centre (do this first)

For each joint (example: waist, joint 0):

```
SPEED 30
J 0 90
```

Then check that the joint is at its home position (waist facing forward, shoulder vertical, elbow
at 90° to the upper arm, wrists straight). If it isn't, nudge it with `CAL 0 TRIM 3`, `CAL 0 TRIM -2` and so on.
Then `J 0 60`. Lower angles should move it one consistent way for all joints of the same kind (e.g. the shoulder leaning forward). If it went the other way, `J 0 90` and `CAL 0 INVERT`.

### 2. Real end points (only for joints that buzz or don't reach their range)

Remove the arm links if you can, or do it slowly. Example for the elbow (joint 2):

```
US 2 1500
US 2 1000
US 2 700
US 2 650
CAL 2 MIN
```

Step the pulse down until the servo **stops moving or starts to buzz**, step back 50 µs, then `CAL 2 MIN`
takes that pulse as 0°. Do the same upwards (`US 2 2000`, `US 2 2300`, …) and finish with `CAL 2 MAX`.
For an inverted joint, `MIN` is still the pulse at 0°, even if it is the bigger number.

### 3. Software limits

Move each joint slowly towards anything it could hit (`J 1 40`, `J 1 30`, …). Note the last safe angle and set it:

```
CAL 1 LO 30
CAL 1 HI 150
```

### 4. Save

```
CAL
CAL SAVE
```

Send the `CAL` table if you want a second opinion. The web page reads the new limits and home pose
from the Pi when it connects. The desktop GUI does not: copy the limits into `JOINTS` at the
top of `host/arm_gui.py` if you use it.

## Good to know

* **Anyone on the network can move the arm** while the servers listen on `0.0.0.0`. Use it on a
  trusted network, or `--bind 127.0.0.1` when you only control it from the Pi itself.
* Several clients may be connected at once; the last command wins.
* When `arm_pi.py` stops, the PCA9685 keeps sending the last pulses, so the servos **hold
  their position** (and stay powered). Send `OFF` or use `--release-on-exit` to let them go limp.
* At start-up the arm moves to HOME, the same as the ESP32 firmware.
* I2C errors (loose wire, brown-out) are logged and the loop keeps running; `GET /api/state`
  shows the error count.
* Python's timing on the Pi 5 is easily good enough here: the PCA9685 generates the
  pulses in hardware, and the Pi only updates the targets 50 times a second.
