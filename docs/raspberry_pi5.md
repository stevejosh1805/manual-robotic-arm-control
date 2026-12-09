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

Same procedure as [calibration.md](calibration.md), but the values live at the top of
`raspi/arm_pi.py` (`PULSE_MIN`, `PULSE_MAX`, `LIMIT_MIN`, `LIMIT_MAX`, `HOME_POSE`,
`PCA9685_OSC_HZ`). Restart the program after editing; no flashing needed.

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
