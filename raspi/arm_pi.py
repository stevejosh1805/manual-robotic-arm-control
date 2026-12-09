#!/usr/bin/env python3
"""
Raspberry Pi 5 controller for the 6-DOF arm (no ESP32 needed).

The Pi drives the PCA9685 directly over I2C (header pins 3/5) and runs the same
speed-limited 50 Hz motion loop and the same text command protocol as
firmware/esp32_arm_controller, so every existing client keeps working:

  console    type commands in this terminal (when started interactively)
  web page   http://<pi-address>:8080   (the repo's index.html: phone / laptop over Wi-Fi)
  TCP        port 5000, one command per line
               python3 ../host/arm_gui.py                      -> port socket://<pi>:5000
               python3 ../host/arm_cli.py --port socket://<pi>:5000
  POT mode   optional 6 potentiometers through two ADS1115 ADCs (--pots)

Commands (one per line, case-insensitive):
  a0,a1,a2,a3,a4,a5   all six targets (deg)       e.g. 90,90,90,90,90,180
  J <i> <deg>         one joint                    e.g. J 5 90
  HOME | STOP | OFF | ON | SPEED <5..360> | MODE SERIAL|POT | ?
  Raspberry Pi only (calibration, saved to raspi/calibration.json):
  CAL                 show the calibration of every joint
  CAL <i> TRIM <deg>  shift a joint's whole range (fix a horn that is a few degrees off)
  CAL <i> INVERT      reverse a joint's direction
  US <i> <us>         send a raw pulse width, to find the real end points
  CAL <i> MIN|MAX [us]   pulse at 0 / 180 deg (no value = the last US pulse)
  CAL <i> LO|HI <deg>    software joint limits;  CAL <i> HOME [deg] (no value = here)
  CAL SAVE | CAL RESET

Run:
  python3 arm_pi.py            # real hardware (I2C bus 1, PCA9685 at 0x40)
  python3 arm_pi.py --sim      # no hardware, on any computer, to try the clients
See docs/raspberry_pi5.md for wiring and setup.
"""

import argparse
import json
import signal
import socket
import socketserver
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

# ------------------------------- configuration -------------------------------
# Defaults. Calibrate with the CAL commands (see docs/raspberry_pi5.md): they are
# saved to raspi/calibration.json, which overrides the values below at start-up.
N = 6
NAMES = ["waist", "shoulder", "elbow", "wrist_roll", "wrist_pitch", "gripper"]
CHANNEL = [0, 1, 2, 3, 4, 5]

# Pulse width (us) at 0 deg and 180 deg -> tune per servo (docs/calibration.md)
PULSE_MIN = [500, 500, 500, 500, 500, 500]
PULSE_MAX = [2500, 2500, 2500, 2400, 2400, 2400]

# Software joint limits (deg)
LIMIT_MIN = [0, 15, 0, 0, 0, 90]          # gripper: 90 = closed
LIMIT_MAX = [180, 165, 180, 180, 180, 180]  # gripper: 180 = open
HOME_POSE = [90, 90, 90, 90, 90, 180]

PCA9685_ADDR = 0x40
PCA9685_OSC_HZ = 27_000_000   # typical board; trim 25-27 MHz if every joint is off
SERVO_HZ = 50
UPDATE_S = 0.02               # 50 Hz motion loop
DEFAULT_SPEED = 90.0          # deg/s

# Optional pots: (ADS1115 address, input) per joint. ADDR->GND = 0x48, ADDR->VDD = 0x49
POT_INPUT = [(0x48, 0), (0x48, 1), (0x48, 2), (0x48, 3), (0x49, 0), (0x49, 1)]
POT_VREF = 3.3                # pots wired between 3V3 and GND
POT_DEADBAND_DEG = 1.5
POT_EMA_ALPHA = 0.15

WEB_PAGE = Path(__file__).resolve().parent.parent / "index.html"
CAL_FILE = Path(__file__).resolve().parent / "calibration.json"
US_RANGE = (400, 2700)        # hard limits for any pulse we send (us)
BANNER = "READY 6DOF-ARM (raspberry-pi)"


# ---------------------------------- I2C --------------------------------------
def open_i2c(bus_num):
    try:
        from smbus2 import SMBus
    except ImportError:
        try:
            from smbus import SMBus  # python3-smbus, preinstalled on Raspberry Pi OS
        except ImportError:
            sys.exit("No I2C library: sudo apt install python3-smbus2  (or pip install smbus2)")
    try:
        return SMBus(bus_num)
    except (FileNotFoundError, PermissionError) as exc:
        sys.exit(f"Cannot open /dev/i2c-{bus_num}: {exc}\n"
                 "Enable I2C (sudo raspi-config nonint do_i2c 0) and add your user to the 'i2c' group.")


class PCA9685:
    MODE1, MODE2, PRESCALE, LED0_ON_L = 0x00, 0x01, 0xFE, 0x06

    def __init__(self, bus, addr=PCA9685_ADDR, osc_hz=PCA9685_OSC_HZ, freq=SERVO_HZ):
        self.bus, self.addr = bus, addr
        w = lambda reg, val: bus.write_byte_data(addr, reg, val)
        try:
            w(self.MODE2, 0x04)                       # totem-pole outputs
            w(self.MODE1, 0x00)                       # wake
            time.sleep(0.005)
        except OSError as exc:
            sys.exit(f"No PCA9685 at 0x{addr:02X} on I2C ({exc}). Check wiring: i2cdetect -y 1")
        prescale = max(3, min(255, round(osc_hz / (4096 * freq)) - 1))
        w(self.MODE1, 0x10)                           # sleep to change the prescaler
        w(self.PRESCALE, prescale)
        w(self.MODE1, 0x00)
        time.sleep(0.005)
        w(self.MODE1, 0xA0)                           # restart + register auto-increment
        self.tick_us = (prescale + 1) * 1e6 / osc_hz  # one PWM count, ~4.9 us

    def _write(self, ch, data):
        self.bus.write_i2c_block_data(self.addr, self.LED0_ON_L + 4 * ch, data)

    def write_us(self, ch, us):
        off = max(0, min(4095, int(us / self.tick_us)))
        self._write(ch, [0, 0, off & 0xFF, off >> 8])

    def release(self, ch):
        self._write(ch, [0, 0, 0, 0x10])              # full OFF -> servo goes limp


class ADS1115:
    def __init__(self, bus, addr):
        self.bus, self.addr = bus, addr

    def read_fraction(self, ch, vref=POT_VREF):
        # single-shot, single-ended AINx, +-4.096 V, 860 SPS, comparator off
        cfg = 0x8000 | ((4 + ch) << 12) | 0x0200 | 0x0100 | 0x00E0 | 0x0003
        self.bus.write_i2c_block_data(self.addr, 0x01, [cfg >> 8, cfg & 0xFF])
        for _ in range(10):
            time.sleep(0.0012)
            hi, _lo = self.bus.read_i2c_block_data(self.addr, 0x01, 2)
            if hi & 0x80:                             # conversion done
                break
        hi, lo = self.bus.read_i2c_block_data(self.addr, 0x00, 2)
        raw = (hi << 8) | lo
        if raw & 0x8000:
            raw -= 1 << 16
        return max(0.0, min(1.0, raw * 4.096 / 32768 / vref))


class Pots:
    def __init__(self, bus):
        self.adcs = {addr: ADS1115(bus, addr) for addr in {a for a, _ in POT_INPUT}}

    def read(self):
        """Pot positions 0..1, one per joint."""
        return [self.adcs[addr].read_fraction(ch) for addr, ch in POT_INPUT]


class SimPWM:
    """Stands in for the PCA9685 with --sim."""

    def __init__(self):
        self.us = [0] * 16

    def write_us(self, ch, us):
        self.us[ch] = int(us)

    def release(self, ch):
        self.us[ch] = 0


# ------------------------------- calibration ---------------------------------
CAL_KEYS = ("min_us", "max_us", "lo", "hi", "home")


def default_calibration():
    return {"min_us": list(map(float, PULSE_MIN)), "max_us": list(map(float, PULSE_MAX)),
            "lo": list(map(float, LIMIT_MIN)), "hi": list(map(float, LIMIT_MAX)),
            "home": list(map(float, HOME_POSE))}


def load_calibration(path, log=print):
    cal = default_calibration()
    if not path.exists():
        return cal
    try:
        data = json.loads(path.read_text())
        for i, name in enumerate(NAMES):
            for key in CAL_KEYS:
                if key in data.get(name, {}):
                    cal[key][i] = float(data[name][key])
        log(f"Calibration loaded from {path}")
    except (OSError, ValueError, TypeError, AttributeError) as exc:
        log(f"Ignoring {path}: {exc} - using the defaults")
        return default_calibration()
    return cal


def save_calibration(path, cal):
    data = {name: {key: round(cal[key][i], 1) for key in CAL_KEYS} for i, name in enumerate(NAMES)}
    path.write_text(json.dumps(data, indent=2) + "\n")


# ------------------------------- controller ----------------------------------
class Arm:
    """Motion loop + command parser. Thread-safe: every client calls handle()."""

    def __init__(self, pwm, pots=None, log=print, cal_file=CAL_FILE):
        self.pwm, self.pots, self.log = pwm, pots, log
        self.cal_file = cal_file
        self.cal = load_calibration(cal_file, log)
        self.lock = threading.Lock()
        self.last_us = [None] * N
        self.cur = list(self.cal["home"])
        self.tgt = list(self.cur)
        self.pot_filt = list(self.cur)
        self.speed = DEFAULT_SPEED
        self.enabled = True
        self.mode = "SERIAL"
        self._running = False
        self._i2c_errors = 0

    # ---- hardware
    def clamp(self, i, deg):
        return max(self.cal["lo"][i], min(self.cal["hi"][i], deg))

    def deg_to_us(self, i, deg):
        lo_us, hi_us = self.cal["min_us"][i], self.cal["max_us"][i]
        return lo_us + (hi_us - lo_us) * deg / 180.0

    def us_to_deg(self, i, us):
        lo_us, hi_us = self.cal["min_us"][i], self.cal["max_us"][i]
        return (us - lo_us) * 180.0 / (hi_us - lo_us)

    def _write(self, i, deg):
        self._write_us(i, self.deg_to_us(i, deg))

    def _write_us(self, i, us):
        us = max(US_RANGE[0], min(US_RANGE[1], us))
        try:
            self.pwm.write_us(CHANNEL[i], us)
        except OSError as exc:
            self._i2c_error(exc)

    def _release_all(self):
        for i in range(N):
            try:
                self.pwm.release(CHANNEL[i])
            except OSError as exc:
                self._i2c_error(exc)

    def _i2c_error(self, exc):
        self._i2c_errors += 1
        if self._i2c_errors in (1, 10, 100) or self._i2c_errors % 1000 == 0:
            self.log(f"I2C error #{self._i2c_errors}: {exc} (check SDA/SCL/GND wiring)")

    # ---- lifecycle
    def start(self):
        for i in range(N):            # stagger start-up to limit inrush current
            self._write(i, self.cur[i])
            time.sleep(0.15)
        self._running = True
        threading.Thread(target=self._loop, name="motion", daemon=True).start()

    def shutdown(self, release=False):
        with self.lock:
            self.tgt = list(self.cur)
            self._running = False
            if release:
                self.enabled = False
                self._release_all()

    def _loop(self):
        last = time.monotonic()
        while self._running:
            next_tick = last + UPDATE_S
            pot_vals = None
            if self.mode == "POT" and self.pots is not None:
                try:
                    pot_vals = self.pots.read()   # ~10 ms, done outside the lock
                except OSError as exc:
                    self._i2c_error(exc)
            now = time.monotonic()
            dt = min(now - last, 0.1)             # no big jump after a stall
            last = now
            with self.lock:
                if pot_vals is not None and self.mode == "POT":
                    self._apply_pots(pot_vals)
                self._step(dt)
            time.sleep(max(0.0, next_tick - time.monotonic()))

    def _apply_pots(self, fractions):
        for i, f in enumerate(fractions):
            deg = self.cal["lo"][i] + (self.cal["hi"][i] - self.cal["lo"][i]) * f
            self.pot_filt[i] += POT_EMA_ALPHA * (deg - self.pot_filt[i])
            if abs(self.pot_filt[i] - self.tgt[i]) > POT_DEADBAND_DEG:
                self.tgt[i] = self.clamp(i, self.pot_filt[i])

    def _step(self, dt):
        max_step = self.speed * dt
        for i in range(N):
            d = self.tgt[i] - self.cur[i]
            if abs(d) < 0.05:
                continue
            self.cur[i] += max(-max_step, min(max_step, d))
            if self.enabled:
                self._write(i, self.cur[i])

    # ---- protocol
    def report(self):
        pos = ",".join(f"{a:.1f}" for a in self.cur)
        return f"POS {pos} MODE {self.mode} SPEED {self.speed:.0f} EN {int(self.enabled)}"

    def state(self):
        with self.lock:
            return {"pos": [round(a, 1) for a in self.cur], "target": [round(a, 1) for a in self.tgt],
                    "mode": self.mode, "speed": self.speed, "enabled": self.enabled,
                    "joints": NAMES, "i2c_errors": self._i2c_errors,
                    "lo": self.cal["lo"], "hi": self.cal["hi"], "home": self.cal["home"],
                    "min_us": self.cal["min_us"], "max_us": self.cal["max_us"]}

    # ---- calibration commands
    def cal_table(self):
        rows = ["CAL  #  joint        0deg_us  180deg_us   lo    hi   home"]
        for i, name in enumerate(NAMES):
            c = {k: self.cal[k][i] for k in CAL_KEYS}
            inv = "  (inverted)" if c["max_us"] < c["min_us"] else ""
            rows.append(f"CAL  {i}  {name:<11} {c['min_us']:7.0f}  {c['max_us']:9.0f}  {c['lo']:4.0f}  "
                        f"{c['hi']:4.0f}  {c['home']:4.0f}{inv}")
        rows.append("OK CAL  (CAL <i> TRIM|MIN|MAX|LO|HI|HOME|INVERT ..., CAL SAVE, US <i> <us>)")
        return "\n".join(rows)

    def _cal_command(self, s):
        parts = s.split()
        if len(parts) == 1:
            return self.cal_table()
        what = parts[1].upper()
        if what == "SAVE":
            try:
                save_calibration(self.cal_file, self.cal)
            except OSError as exc:
                return f"ERR cannot write {self.cal_file}: {exc}"
            return f"OK CAL SAVED {self.cal_file}"
        if what == "RESET":
            self.cal = default_calibration()
            self.tgt = [self.clamp(i, a) for i, a in enumerate(self.tgt)]
            self._rewrite_all()
            return "OK CAL RESET to the defaults (CAL SAVE to keep)"
        try:
            i = int(parts[1])
            key = parts[2].upper()
        except (IndexError, ValueError):
            return "ERR CAL <i> TRIM|MIN|MAX|LO|HI|HOME|INVERT [value]"
        if not 0 <= i < N:
            return "ERR joint 0..5"
        value = None
        if len(parts) > 3:
            try:
                value = float(parts[3])
            except ValueError:
                return "ERR value must be a number"
        c = self.cal
        if key == "INVERT":
            c["min_us"][i], c["max_us"][i] = c["max_us"][i], c["min_us"][i]
        elif key == "TRIM":
            if value is None or abs(value) > 45:
                return "ERR CAL <i> TRIM <deg>, -45..45"
            shift = value * (c["max_us"][i] - c["min_us"][i]) / 180.0
            if not all(US_RANGE[0] <= c[k][i] + shift <= US_RANGE[1] for k in ("min_us", "max_us")):
                return f"ERR pulse range would leave {US_RANGE[0]}..{US_RANGE[1]} us"
            c["min_us"][i] += shift
            c["max_us"][i] += shift
        elif key in ("MIN", "MAX"):
            if value is None:
                value = self.last_us[i]          # the pulse last sent with US <i> <us>
                if value is None:
                    return f"ERR CAL {i} {key} <us>, or find it first with US {i} <us>"
            if not US_RANGE[0] <= value <= US_RANGE[1]:
                return f"ERR pulse {US_RANGE[0]}..{US_RANGE[1]} us"
            other = c["max_us" if key == "MIN" else "min_us"][i]
            if abs(other - value) < 300:
                return "ERR 0deg and 180deg pulses must be at least 300 us apart"
            c["min_us" if key == "MIN" else "max_us"][i] = value
        elif key in ("LO", "HI"):
            if value is None or not 0 <= value <= 180:
                return f"ERR CAL <i> {key} <0..180>"
            lo = value if key == "LO" else c["lo"][i]
            hi = value if key == "HI" else c["hi"][i]
            if lo >= hi:
                return "ERR LO must be below HI"
            c["lo"][i], c["hi"][i] = lo, hi
            c["home"][i] = self.clamp(i, c["home"][i])
            self.tgt[i] = self.clamp(i, self.tgt[i])
        elif key == "HOME":
            if value is None:
                value = self.cur[i]
            c["home"][i] = self.clamp(i, value)
        else:
            return "ERR CAL <i> TRIM|MIN|MAX|LO|HI|HOME|INVERT [value]"
        if key in ("INVERT", "TRIM", "MIN", "MAX"):
            self.last_us[i] = None
            if self.enabled:
                self._write(i, self.cur[i])  # show the effect right away
        c_i = {k: round(c[k][i], 1) for k in CAL_KEYS}
        return (f"OK CAL {i} {NAMES[i]}: 0deg={c_i['min_us']:g}us 180deg={c_i['max_us']:g}us "
                f"lo={c_i['lo']:g} hi={c_i['hi']:g} home={c_i['home']:g}  (CAL SAVE to keep)")

    def _us_command(self, s):
        parts = s.split()
        try:
            i, us = int(parts[1]), float(parts[2])
        except (IndexError, ValueError):
            return "ERR US <i> <microseconds>"
        if not 0 <= i < N:
            return "ERR joint 0..5"
        if not US_RANGE[0] <= us <= US_RANGE[1]:
            return f"ERR pulse {US_RANGE[0]}..{US_RANGE[1]} us"
        self.enabled = True
        self.cur[i] = self.tgt[i] = self.us_to_deg(i, us)   # J moves on smoothly from here
        self.last_us[i] = us
        self._write_us(i, us)
        return f"OK US {i} {us:g}us (= {self.cur[i]:.1f} deg now)"

    def _rewrite_all(self):
        if self.enabled:
            for i in range(N):
                self._write(i, self.cur[i])

    def handle(self, line):
        """Run one command line, return the reply line ('' for a blank line)."""
        s = line.strip()[:256]
        if not s:
            return ""
        up = s.upper()
        with self.lock:
            if up == "?":
                return self.report()
            if up == "HOME":
                self.tgt = list(self.cal["home"])
                return "OK HOME"
            if up == "STOP":
                self.tgt = list(self.cur)
                return "OK STOP"
            if up == "OFF":
                self.enabled = False
                self._release_all()
                return "OK OFF"
            if up == "ON":
                self.enabled = True
                for i in range(N):
                    self._write(i, self.cur[i])
                return "OK ON"
            if up == "CAL" or up.startswith("CAL "):
                return self._cal_command(s)
            if up.startswith("US "):
                if self.mode != "SERIAL":
                    return "ERR in POT mode"
                return self._us_command(s)
            if up.startswith("SPEED"):
                try:
                    v = float(s[5:])
                except ValueError:
                    v = 0
                if not 5 <= v <= 360:
                    return "ERR speed 5..360"
                self.speed = v
                return "OK SPEED"
            if up.startswith("MODE"):
                if "POT" in up[4:]:
                    if self.pots is None:
                        return "ERR no ADC (start arm_pi.py with --pots)"
                    self.mode = "POT"
                    self.pot_filt = list(self.cur)
                elif "SERIAL" in up[4:]:
                    self.mode = "SERIAL"
                    self.tgt = list(self.cur)
                else:
                    return "ERR MODE SERIAL|POT"
                return "OK MODE"
            if up.startswith("J ") or up == "J":
                if self.mode != "SERIAL":
                    return "ERR in POT mode"
                parts = s.split()
                try:
                    i, deg = int(parts[1]), float(parts[2])
                except (IndexError, ValueError):
                    return "ERR J <i> <deg>"
                if not 0 <= i < N:
                    return "ERR joint 0..5"
                self.tgt[i] = self.clamp(i, deg)
                return "OK"

            # "a0,a1,a2,a3,a4,a5"
            if self.mode != "SERIAL":
                return "ERR in POT mode"
            try:
                vals = [float(t) for t in s.split(",")]
            except ValueError:
                return "ERR unknown command"
            if len(vals) != N:
                return "ERR need 6 comma-separated angles"
            self.tgt = [self.clamp(i, v) for i, v in enumerate(vals)]
            return "OK"


# --------------------------------- servers -----------------------------------
class LineHandler(socketserver.StreamRequestHandler):
    """Raw TCP: same lines as the ESP32 serial port (pyserial socket:// works)."""

    def handle(self):
        arm = self.server.arm
        self.wfile.write((BANNER + "\n").encode())
        for raw in self.rfile:
            reply = arm.handle(raw.decode(errors="replace"))
            if reply:
                self.wfile.write((reply + "\n").encode())


class TCPServer(socketserver.ThreadingTCPServer):
    daemon_threads = True
    allow_reuse_address = True


class WebHandler(BaseHTTPRequestHandler):
    """Serves index.html plus a tiny API the page uses when it is loaded from the Pi."""

    def _send(self, code, body, ctype):
        data = body.encode() if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = self.path.split("?")[0]
        if path in ("/", "/index.html"):
            try:
                self._send(200, WEB_PAGE.read_bytes(), "text/html; charset=utf-8")
            except OSError:
                self._send(500, f"{WEB_PAGE} not found", "text/plain")
        elif path == "/api/ping":
            self._send(200, json.dumps({"ok": True, "device": "raspberry-pi", "banner": BANNER}),
                       "application/json")
        elif path == "/api/state":
            self._send(200, json.dumps(self.server.arm.state()), "application/json")
        else:
            self._send(404, "not found", "text/plain")

    def do_POST(self):
        if self.path.split("?")[0] != "/api/cmd":
            self._send(404, "not found", "text/plain")
            return
        length = min(int(self.headers.get("Content-Length") or 0), 4096)
        body = self.rfile.read(length).decode(errors="replace")
        replies = [r for r in (self.server.arm.handle(l) for l in body.splitlines()) if r]
        self._send(200, "\n".join(replies), "text/plain; charset=utf-8")

    def log_message(self, *_args):  # the page sends up to 20 requests/s: keep the terminal quiet
        pass


def local_addresses(bind):
    """Names to reach this Pi by, for the start-up message."""
    if bind not in ("0.0.0.0", ""):
        return [bind]
    names = []
    try:  # the address of the interface that has the default route; no packet is sent
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("192.0.2.1", 9))
            names.append(s.getsockname()[0])
    except OSError:
        pass
    names.append(socket.gethostname() + ".local")
    return names


def serve(server, name):
    threading.Thread(target=server.serve_forever, name=name, daemon=True).start()


# ---------------------------------- main -------------------------------------
def main():
    ap = argparse.ArgumentParser(description="Raspberry Pi 5 robotic arm controller")
    ap.add_argument("--sim", action="store_true", help="no hardware: simulate the PCA9685")
    ap.add_argument("--bus", type=int, default=1, help="I2C bus number (default 1 = header pins 3/5)")
    ap.add_argument("--addr", type=lambda x: int(x, 0), default=PCA9685_ADDR, help="PCA9685 address")
    ap.add_argument("--pots", action="store_true", help="enable POT mode (two ADS1115 at 0x48/0x49)")
    ap.add_argument("--bind", default="0.0.0.0", help="address to listen on (127.0.0.1 = this Pi only)")
    ap.add_argument("--web-port", type=int, default=8080, help="web page port, 0 = off")
    ap.add_argument("--tcp-port", type=int, default=5000, help="raw TCP command port, 0 = off")
    ap.add_argument("--cal", type=Path, default=CAL_FILE, help="calibration file (default raspi/calibration.json)")
    ap.add_argument("--no-console", action="store_true", help="don't read commands from the terminal")
    ap.add_argument("--release-on-exit", action="store_true",
                    help="cut servo power on exit (default: hold the last position)")
    args = ap.parse_args()

    if args.sim:
        pwm, pots = SimPWM(), None
        print("SIMULATION: no I2C hardware is used")
    else:
        bus = open_i2c(args.bus)
        pwm = PCA9685(bus, args.addr)
        pots = Pots(bus) if args.pots else None

    arm = Arm(pwm, pots, cal_file=args.cal)
    print("Moving to HOME - keep clear of the arm")
    arm.start()

    hosts = local_addresses(args.bind)
    if args.tcp_port:
        tcp = TCPServer((args.bind, args.tcp_port), LineHandler)
        tcp.arm = arm
        serve(tcp, "tcp")
        print(f"TCP commands : GUI/CLI port  socket://{hosts[0]}:{args.tcp_port}")
    if args.web_port:
        web = ThreadingHTTPServer((args.bind, args.web_port), WebHandler)
        web.daemon_threads = True
        web.arm = arm
        serve(web, "web")
        print("Web page     : " + "   or   ".join(f"http://{h}:{args.web_port}/" for h in hosts))
    print(BANNER)
    print(arm.report())

    done = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: done.set())
    try:
        if sys.stdin.isatty() and not args.no_console:
            print("Type commands (HOME, J 5 90, 90,90,90,90,90,180, SPEED 60, ?, OFF ...); 'quit' exits.")
            while not done.is_set():
                line = input("> ")
                if line.strip().lower() in ("quit", "exit"):
                    break
                reply = arm.handle(line)
                if reply:
                    print(reply)
        else:
            done.wait()
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        arm.shutdown(release=args.release_on_exit)
        print("\nStopped" + (" - servos released" if args.release_on_exit else " - servos holding position"))


if __name__ == "__main__":
    main()
