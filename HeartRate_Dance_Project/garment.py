"""
garment.py -- controller for the heart-rate responsive garment.

Talks to garment_firmware.ino (Arduino Uno R4 WiFi) over WiFi or USB, turns a heart-rate
signal into motor and LED set-points, and records every trial to CSV.
dashboard.py is the user interface; this file has no UI code.

    Heart-rate source (trial signal / manual slider / smartwatch)
        -> mapping (corset position, arm speed, LED pulse period)
        -> "S" set-points at 20 Hz -> Arduino -> servos and LEDs
    Arduino telemetry (20 Hz) -> forces, positions, speeds -> charts + CSV
"""

import json
import math
import queue
import random
import socket
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Callable, Optional

import numpy as np

import analysis

HERE = Path(__file__).resolve().parent
SETTINGS_FILE = HERE / "settings.json"

STEPS_PER_REV = 4096          # STS3215: 4096 steps per turn, speeds in steps/s
CURRENT_MA_PER_UNIT = 6.5     # STS3215 present-current register unit
TCP_PORT, UDP_PORT = 2323, 2324
CONTROL_HZ = 20

DEFAULTS = {
    # heart rate -> garment mapping
    "hr_low": 60.0, "hr_high": 160.0,
    "corset_calibrated": False,                           # True once a max (travel) has been saved
    "corset_travel": 0,                                   # signed servo steps neutral -> max (saved)
    "corset_neutral": 2048, "corset_max": 2048,          # servo steps for THIS power-up (neutral re-set each time)
    "corset_speed_dps": 45.0, "corset_accel": 20,         # deg/s, x100 steps/s^2
    "corset_torque_pct": 50.0, "corset_overload_pct": 90.0,
    "arm_rpm_low": 15.0, "arm_rpm_high": 40.0,            # 1 turn per 4 beats; STS3215 max ~45 rpm at 7.4 V
    "arm_max_rpm": 45.0, "arm_reverse": False,
    "arm_accel": 30, "arm_torque_pct": 70.0,
    # LEDs
    "led_on": True, "led_wave": "colour", "led_color_a": "#ffffff", "led_color_b": "#ff5a5a",
    "led_brightness": 120, "led_wave_deg": 51, "led_depth_pct": 0,
    "led_beats_per_pulse": 1.0, "led_max_ma": 1500,
    # safety (enforced on the Arduino)
    "max_servo_ma": 3000, "min_voltage": 6.0, "max_temp_c": 65, "watchdog_ms": 1500,
    # force sensors
    # C10 thin-film sensor datasheet curve: R(kOhm) = A * F(g)^-B, A = 194.46, B = 0.665, range ~2 kg
    # divider resistor: "pullup"   = D2/D3 internal pull-ups jumpered to A0/A1 (calibrate each in the dashboard)
    #                   "analog"   = A0/A1's own internal pull-ups, experimental (calibrate the same way)
    #                   "external" = a real resistor from each pin to 5 V (fsr_r_fixed)
    "fsr_source": "pullup", "fsr_pullup_L": 30000.0, "fsr_pullup_R": 30000.0, "fsr_pullup_cal_L": False, "fsr_pullup_cal_R": False,
    "fsr_wiring": "to_gnd", "fsr_r_fixed": 10000.0,
    "fsr_model": "c10", "fsr_a": 194.46, "fsr_b": 0.665, "fsr_range_g": 2000.0,
    "force_avg_n": 5,                                     # moving average over N samples (20 Hz); 1 = off
    "motor_avg_n": 5,                                     # same, for the plotted arm speed and servo loads
    # trials
    "steady_values": "70, 110, 150", "steady_hold_s": 60.0,
    "step_base": 60.0, "step_values": "105, 150",
    "step_pre_s": 10.0, "step_hold_s": 40.0, "step_post_s": 30.0,
    "ramp_low": 60.0, "ramp_high": 150.0, "ramp_slopes": "1, 2, 4", "ramp_dirs": "both",
    "ramp_pre_s": 10.0, "ramp_total_s": 120.0,
    "ex_rest": 60.0, "ex_target": 150.0, "ex_onset_s": 30.0, "ex_tau_on": 38.19,
    "ex_recovery_s": 390.0, "ex_tau_off": 48.11, "ex_total_s": 630.0,
    "noise_bpm": 0.0, "settle_s": 5.0, "rest_between_s": 15.0, "repeats": 1,
    "label": "",
    # live sources
    "manual_hr": 80.0, "firebase_url": "",
    # connection
    "conn_mode": "wifi", "wifi_host": "", "serial_port": "",
    "data_dir": "data",
}


def load_settings() -> dict:
    s = dict(DEFAULTS)
    if SETTINGS_FILE.exists():
        try:
            saved = json.loads(SETTINGS_FILE.read_text())
            if "force_avg_n" not in saved:      # settings from before the C10 curve: use the new sensor defaults
                for k in ("fsr_model", "fsr_a", "fsr_b"):
                    saved.pop(k, None)
            if "corset_travel" not in saved and saved.get("corset_calibrated"):   # single-turn settings
                saved["corset_travel"] = int(saved.get("corset_max", 2048)) - int(saved.get("corset_neutral", 2048))
            s.update({k: v for k, v in saved.items() if k in DEFAULTS})
            s["corset_calibrated"] = bool(s["corset_calibrated"] and s["corset_travel"])
            s["corset_max"] = s["corset_neutral"] + s["corset_travel"]
        except (OSError, ValueError):
            pass
    return s


def save_settings(s: dict) -> None:
    SETTINGS_FILE.write_text(json.dumps(s, indent=2))


def hex_rgb(h: str):
    h = str(h).strip().lstrip("#")
    if len(h) != 6:
        raise ValueError(f"colour {h!r} is not #RRGGBB")
    return tuple(int(h[i:i + 2], 16) for i in (0, 2, 4))


def steps_to_deg(steps):
    return steps * 360.0 / STEPS_PER_REV


def rpm_to_steps(rpm):
    return rpm * STEPS_PER_REV / 60.0


def steps_to_rpm(steps_s):
    return steps_s * 60.0 / STEPS_PER_REV


# ----------------------------------------------------------------------------- mapping
def hr_fraction(hr, s):
    return min(1.0, max(0.0, (hr - s["hr_low"]) / (s["hr_high"] - s["hr_low"])))


CORSET_MAX_TRAVEL = 20480     # 5 turns; the firmware enforces the same limit


def corset_offset_steps(hr, s) -> int:
    """Corset goal in servo steps from neutral (what S commands carry)."""
    return int(round(hr_fraction(hr, s) * s["corset_travel"]))


def corset_goal_steps(hr, s) -> int:
    return s["corset_neutral"] + corset_offset_steps(hr, s)


def arm_rpm_requested(hr, s) -> float:
    """Linear map, extended beyond the HR range, never negative. Before the speed limit."""
    lo, hi = s["hr_low"], s["hr_high"]
    rpm = s["arm_rpm_low"] + (hr - lo) * (s["arm_rpm_high"] - s["arm_rpm_low"]) / (hi - lo)
    return max(0.0, rpm)


def arm_rpm_command(hr, s) -> float:
    return min(arm_rpm_requested(hr, s), s["arm_max_rpm"])


def led_period_ms(hr, s) -> int:
    return int(round(60000.0 / max(hr, 20.0) * s["led_beats_per_pulse"]))


def tighten_sign(s) -> int:
    return -1 if s["corset_travel"] < 0 else 1


def corset_deg(steps, s):
    """Corset angle in degrees from neutral, positive = tighter."""
    return steps_to_deg((steps - s["corset_neutral"]) * tighten_sign(s))


def arm_saturation_bpm(s) -> Optional[float]:
    """Heart rate above which the arm cannot spin any faster (None if never)."""
    lo, hi = s["hr_low"], s["hr_high"]
    slope = (s["arm_rpm_high"] - s["arm_rpm_low"]) / (hi - lo)
    if s["arm_rpm_low"] >= s["arm_max_rpm"]:
        return -math.inf
    if slope <= 0:
        return None
    return lo + (s["arm_max_rpm"] - s["arm_rpm_low"]) / slope


# ----------------------------------------------------------------------------- force sensors
G_TO_N = 9.80665e-3
R_MIN_KOHM = 0.3          # below this the reading is not a believable sensor: short circuit or floating pin


def divider_ohms(s, side):
    """The resistor that pulls the sensor pin up to 5 V, in ohms (side = "L" or "R")."""
    return s["fsr_r_fixed"] if s["fsr_source"] == "external" else s[f"fsr_pullup_{side}"]


def adc_to_kohm(adc, adc_max, s, side="L") -> float:
    """Sensor resistance from a voltage divider with a fixed resistor (both ratiometric to 5 V).
    to_gnd : sensor between the pin and GND, fixed resistor from the pin to 5 V (pressing LOWERS the reading)
    to_vcc : sensor between 5 V and the pin, fixed resistor from the pin to GND (pressing RAISES the reading)
    Returns inf when the sensor is open (not pressed), nan when there is no reading."""
    if adc is None or adc < 0:
        return float("nan")
    v = adc / adc_max
    rf = divider_ohms(s, side) / 1000.0
    if s["fsr_source"] != "external" or s["fsr_wiring"] == "to_gnd":
        return math.inf if v >= 0.995 else rf * v / (1.0 - v)
    return math.inf if v <= 0.005 else rf * (1.0 - v) / v


def kohm_to_force(r, s) -> float:
    """Force in newtons from sensor resistance in kOhm.
    c10    : datasheet power law R = A * F^-B with F in grams (default A = 194.46, B = 0.665).
             Edit A and B after calibrating with known weights.
    fsr402 : Interlink FSR 402 curve (conductance / 80), for that sensor only."""
    if math.isnan(r):
        return float("nan")
    if math.isinf(r):
        return 0.0
    if r < R_MIN_KOHM:
        return float("nan")
    if s["fsr_model"] == "fsr402":
        g = 1000.0 / r                          # microsiemens
        return g / 80.0 if g <= 1000 else 12.5 + (g - 1000.0) / 30.0
    # Above the rated range (fsr_range_g) this extrapolates the curve: the value is kept, and flagged
    # as over range by is_over_range(), rather than dropped.
    return (s["fsr_a"] / r) ** (1.0 / s["fsr_b"]) * G_TO_N


def is_over_range(force, s) -> int:
    """1 when a valid force is above the sensor's rated range (extrapolated, less trustworthy)."""
    return int(force is not None and math.isfinite(force) and force > s["fsr_range_g"] * G_TO_N)


def adc_to_force(adc, adc_max, s, side="L") -> float:
    return kohm_to_force(adc_to_kohm(adc, adc_max, s, side), s)


def pullup_from_known(adc, adc_max, known_ohms):
    """Pull-up resistance measured with a known resistor in place of the sensor (pin to GND)."""
    if adc is None or not 0 < adc < adc_max:
        return float("nan")
    return known_ohms * (adc_max - adc) / adc


def force_to_adc(force, adc_max, s):
    """Inverse of the c10 / to_gnd model; used only by the simulator."""
    if force <= 0:
        return adc_max
    r = s["fsr_a"] * (force / G_TO_N) ** -s["fsr_b"]
    return adc_max * r / (r + divider_ohms(s, "L") / 1000.0)


class MovingAverage:
    """Mean of the last n finite values (nan readings are skipped, not averaged in)."""
    def __init__(self):
        self.buf = deque()

    def __call__(self, x, n):
        n = max(1, int(n))
        if x is not None and math.isfinite(x):
            self.buf.append(x)
        while len(self.buf) > n:
            self.buf.popleft()
        if x is None or not math.isfinite(x):
            return float("nan")
        return sum(self.buf) / len(self.buf)


# ----------------------------------------------------------------------------- trial signals
@dataclass
class Trial:
    kind: str
    label: str
    duration: float
    fn: Callable[[float], float]
    params: dict = field(default_factory=dict)


def parse_values(text, lo=30, hi=220):
    vals = []
    for part in str(text).replace(";", ",").split(","):
        part = part.strip()
        if part:
            v = float(part)
            if not lo <= v <= hi:
                raise ValueError(f"{v:g} is outside {lo}-{hi}")
            vals.append(v)
    if not vals:
        raise ValueError("no values given")
    return vals


def steady_trial(v, hold):
    return Trial("steady", f"steady_{v:g}bpm", hold, lambda t: v, {"hr": v, "hold_s": hold})


def step_trial(base, v, pre, hold, post):
    def fn(t):
        return v if pre <= t < pre + hold else base
    return Trial("step", f"step_{base:g}to{v:g}bpm", pre + hold + post, fn,
                 {"base": base, "hr": v, "pre_s": pre, "hold_s": hold, "post_s": post})


def ramp_trial(lo, hi, slope, pre, total, up=True):
    ramp_s = (hi - lo) / slope
    total = max(total, pre + ramp_s + 10.0)
    start, end = (lo, hi) if up else (hi, lo)
    sgn = 1 if up else -1

    def fn(t):
        if t < pre:
            return start
        return start + sgn * min(slope * (t - pre), hi - lo)
    d = "up" if up else "down"
    return Trial(f"ramp_{d}", f"ramp_{d}_{slope:g}bpm_s", total, fn,
                 {"low": lo, "high": hi, "slope_bpm_s": slope * sgn, "pre_s": pre, "ramp_s": ramp_s})


def exercise_trial(rest, target, onset, tau_on, recovery, tau_off, total):
    def on(t):
        return rest + (target - rest) * (1 - math.exp(-(t - onset) / tau_on))
    hr_rec = on(recovery)

    def fn(t):
        if t < onset:
            return rest
        if t < recovery:
            return on(t)
        return rest + (hr_rec - rest) * math.exp(-(t - recovery) / tau_off)
    return Trial("exercise", f"exercise_{target:g}bpm", total, fn,
                 {"rest": rest, "target": target, "onset_s": onset, "tau_on_s": tau_on,
                  "recovery_s": recovery, "tau_off_s": tau_off})


def build_trials(kind, s) -> list:
    if kind == "steady":
        tr = [steady_trial(v, s["steady_hold_s"]) for v in parse_values(s["steady_values"])]
    elif kind == "step":
        tr = [step_trial(s["step_base"], v, s["step_pre_s"], s["step_hold_s"], s["step_post_s"])
              for v in parse_values(s["step_values"])]
    elif kind == "ramp":
        slopes = parse_values(s["ramp_slopes"], 0.05, 50)
        dirs = {"up": [True], "down": [False]}.get(s["ramp_dirs"], [True, False])
        tr = [ramp_trial(s["ramp_low"], s["ramp_high"], k, s["ramp_pre_s"], s["ramp_total_s"], up)
              for up in dirs for k in slopes]
    elif kind == "exercise":
        if not s["ex_onset_s"] < s["ex_recovery_s"] < s["ex_total_s"]:
            raise ValueError("need onset < recovery < total")
        tr = [exercise_trial(s["ex_rest"], s["ex_target"], s["ex_onset_s"], s["ex_tau_on"],
                             s["ex_recovery_s"], s["ex_tau_off"], s["ex_total_s"])]
    else:
        raise ValueError(f"unknown trial type {kind!r}")
    reps = max(1, int(s["repeats"]))
    return [t for t in tr for _ in range(reps)]


class Noise:
    """Low-pass filtered random wobble (std = amplitude/2, clipped to +-amplitude)."""
    def __init__(self, seed=None, tau=1.5):
        self.rng = random.Random(seed)
        self.tau, self.x = tau, 0.0

    def step(self, amp, dt):
        if amp <= 0:
            self.x = 0.0
            return 0.0
        sigma = amp / 2
        self.x += -self.x * dt / self.tau + sigma * math.sqrt(2 * dt / self.tau) * self.rng.gauss(0, 1)
        return max(-amp, min(amp, self.x))


# ----------------------------------------------------------------------------- links
class Link:
    """A line-based connection. Received lines go to on_line (from a reader thread)."""
    name = "link"

    def __init__(self):
        self.on_line: Callable[[str], None] = lambda line: None
        self.alive = False

    def send(self, line: str):
        raise NotImplementedError

    def close(self):
        self.alive = False


class TcpLink(Link):
    def __init__(self, host, port=TCP_PORT):
        super().__init__()
        self.name = f"WiFi {host}:{port}"
        self.sock = socket.create_connection((host, port), timeout=4)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(0.5)
        self.lock = threading.Lock()
        self.alive = True
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        buf = b""
        while self.alive:
            try:
                chunk = self.sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not chunk:
                break
            buf += chunk
            *lines, buf = buf.split(b"\n")
            for ln in lines:
                self.on_line(ln.decode("utf-8", "replace").strip())
        self.alive = False

    def send(self, line):
        if not self.alive:
            return
        try:
            with self.lock:
                self.sock.sendall((line + "\n").encode())
        except OSError:
            self.alive = False

    def close(self):
        self.alive = False
        try:
            self.sock.close()
        except OSError:
            pass


class SerialLink(Link):
    def __init__(self, port, baud=115200):
        super().__init__()
        import serial
        self.name = f"USB {port}"
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.lock = threading.Lock()
        self.alive = True
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        while self.alive:
            try:
                raw = self.ser.readline()
            except Exception:
                break
            if raw:
                self.on_line(raw.decode("utf-8", "replace").strip())
        self.alive = False

    def send(self, line):
        if not self.alive:
            return
        try:
            with self.lock:
                self.ser.write((line + "\n").encode())
        except Exception:
            self.alive = False

    def close(self):
        self.alive = False
        try:
            self.ser.close()
        except Exception:
            pass


def list_serial_ports():
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    ports = []
    for p in list_ports.comports():
        if p.device.startswith("/dev/tty.") and p.device.replace("/dev/tty.", "/dev/cu.") != p.device:
            continue                                   # macOS: use the cu. twin
        ports.append((p.device, f"{p.device}  {p.description or ''}".strip()))
    ports.sort(key=lambda x: ("usbmodem" not in x[0] and "COM" not in x[0], x[0]))
    return ports


def discover(timeout=1.5):
    """Broadcast GARMENT? and return the boards that answer: [(ip, port), ...]."""
    found = []
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.settimeout(0.2)
    try:
        for _ in range(2):
            try:
                s.sendto(b"GARMENT?", ("255.255.255.255", UDP_PORT))
            except OSError:
                pass
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                data, addr = s.recvfrom(256)
            except socket.timeout:
                continue
            parts = data.decode(errors="replace").split()
            if len(parts) >= 3 and parts[0] == "GARMENT":
                hit = (parts[1], int(parts[2]))
                if hit not in found:
                    found.append(hit)
    finally:
        s.close()
    return found


# ----------------------------------------------------------------------------- simulator
class SimLink(Link):
    """Pretends to be the Arduino + garment, speaking the same protocol. For testing without hardware."""
    name = "Simulator"

    def __init__(self):
        super().__init__()
        self.alive = True
        self.inbox = queue.Queue()
        self.cfg = {"cn": 2048, "cv": 0, "cs": 500, "ca": 20, "am": 3000, "aa": 30,
                    "wd": 1500, "tp": 50}
        self.cal = False
        self.pos, self.idle_goal = 1950.0, 1950
        self.arm_pos, self.arm_spd = 0.0, 0.0
        self.seq, self.run_goal, self.run_arm, self.last_s = -1, 2048, 0, -1e9
        self.fault, self.torque = 0, True
        threading.Thread(target=self._run, daemon=True).start()

    def send(self, line):
        if self.alive:
            self.inbox.put(line.strip())

    def _reply(self, text):
        self.on_line(text)

    def _handle(self, line, now):
        p = line.split(",")
        c = p[0]
        if c == "?":
            self._reply(self._ready())
        elif c == "S" and len(p) == 5:
            if self.fault:
                return
            self.seq, self.run_goal, self.run_arm = int(p[1]), int(p[2]), int(p[3])
            self.last_s = now
        elif c == "C" and len(p) >= 3:
            self.cfg[p[1]] = int(p[2])
            if p[1] == "cv":
                self.cfg["cv"] = max(-20480, min(20480, self.cfg["cv"]))
            self._reply(f"OK C {p[1]}")
        elif c == "N":
            self.seq, self.last_s = -1, -1e9
            if self.cal:
                self.idle_goal = self.cfg["cn"]
            self._reply("OK N")
        elif c == "J":
            if self.running(now):
                self._reply("ERR J only when idle, no fault, torque on")
            else:
                self.idle_goal = int(max(-28000, min(28000, self.idle_goal + max(-1024, min(1024, int(p[1]))))))
                self._reply("OK J")
        elif c == "NEUTRAL":
            if self.running(now) or self.fault:
                self._reply("ERR NEUTRAL only when idle, no fault")
            else:
                self.cfg["cn"], self.cal = int(self.pos), True
                self.idle_goal = self.cfg["cn"]
                self._reply(f"OK NEUTRAL {self.cfg['cn']}")
        elif c == "TQ":
            self.torque = p[1] != "0"
            self.idle_goal = int(self.pos)
            self._reply(f"OK TQ {int(self.torque)}")
        elif c == "X":
            self._fault(1, "emergency stop")
            self._reply("OK X")
        elif c == "R":
            self.fault, self.seq, self.last_s = 0, -1, -1e9
            if self.cal:
                self.idle_goal = self.cfg["cn"]
            self._reply(self._ready())

    def _ready(self):
        return (f"READY GARMENT 2 ADCMAX=4095 FP=1 RINGS=7 M1=ok M2=ok FAULT={self.fault} "
                f"CAL={int(self.cal)} CN={self.cfg['cn']} CV={self.cfg['cv']} IP=sim")

    def _fault(self, code, text):
        if not self.fault:
            self.fault = code
            if self.cal:
                self.idle_goal = self.cfg["cn"]
            self._reply(f"FAULT,{code},{text}")

    def running(self, now):
        return self.seq >= 0 and (now - self.last_s) * 1000 < self.cfg["wd"] and not self.fault

    def _run(self):
        dt = 0.01
        next_t = time.monotonic()
        next_tel = next_t
        rng = random.Random(1)
        fs = {"fsr_source": "pullup", "fsr_pullup_L": 30000.0, "fsr_a": 194.46, "fsr_b": 0.665}
        was_running = False
        while self.alive:
            now = time.monotonic()
            while not self.inbox.empty():
                self._handle(self.inbox.get(), now)
            run = self.running(now)
            if was_running and not run and self.cal:
                self.idle_goal = self.cfg["cn"]
            was_running = run
            lo, hi = sorted((0, self.cfg["cv"]))
            goal = (self.cfg["cn"] + max(lo, min(hi, self.run_goal)) if self.cal else self.idle_goal) if run \
                else self.idle_goal
            arm_cmd = max(-self.cfg["am"], min(self.cfg["am"], self.run_arm)) if run else 0
            if self.torque:
                step = self.cfg["cs"] * dt
                self.pos += max(-step, min(step, goal - self.pos))
                arm_cmd_eff = max(-3070, min(3070, arm_cmd))              # ~45 rpm at 7.4 V
                acc = self.cfg["aa"] * 100 * dt
                self.arm_spd += max(-acc, min(acc, arm_cmd_eff - self.arm_spd))
            self.arm_pos = (self.arm_pos + self.arm_spd * dt) % 4096
            if now >= next_tel:
                next_tel += self.cfg["tp"] / 1000
                span = self.cfg["cv"] or 1
                tight = min(1.2, max(0.0, (self.pos - self.cfg["cn"]) / span))
                fl = 12 * tight ** 1.4 + rng.gauss(0, 0.3) + 0.3 * math.sin(self.arm_pos / 4096 * 2 * math.pi)
                fr = 10 * tight ** 1.4 + rng.gauss(0, 0.3)
                aL = force_to_adc(max(0, fl), 4095, fs) * 10
                aR = force_to_adc(max(0, fr), 4095, fs) * 10
                c_load = int(80 + 400 * tight)
                a_load = int(120 + abs(self.arm_spd) * 0.05)
                c_cur, a_cur = int(c_load * 0.25), int(a_load * 0.3)
                flags = (1 if run else 0) | (2 if self.cal else 0) | 4 | 8 | (16 if self.torque else 0)
                self._reply(
                    f"T,{int(now * 1000) & 0xFFFFFFFF},{self.seq},{int(aL)},{int(aR)},{int(self.pos)},"
                    f"{int(self.cfg['cs'] if abs(goal - self.pos) > 1 else 0)},{c_load},{c_cur},"
                    f"{int(self.arm_pos)},{int(self.arm_spd)},{a_load},{a_cur},74,31,33,"
                    f"{int(goal)},{int(arm_cmd)},100,{flags},{self.fault}")
            next_t += dt
            time.sleep(max(0.0, next_t - time.monotonic()))


# ----------------------------------------------------------------------------- recording
CSV_COLUMNS = [
    "t_s", "arduino_ms", "hr_set_bpm", "hr_applied_bpm",
    "adc_L", "adc_R", "R_L_kohm", "R_R_kohm",
    "force_L_N", "force_R_N", "force_max_N", "force_L_raw_N", "force_R_raw_N", "force_max_raw_N",
    "force_L_over", "force_R_over", "force_max_over",
    "corset_target_deg", "corset_goal_deg", "corset_pos_deg", "corset_pos_steps",
    "corset_load_pct", "corset_load_avg_pct", "corset_current_mA",
    "arm_target_rpm", "arm_cmd_rpm", "arm_speed_rpm", "arm_speed_avg_rpm", "arm_load_pct", "arm_load_avg_pct",
    "arm_current_mA",
    "supply_V", "corset_temp_C", "arm_temp_C", "led_period_ms", "led_limit_pct", "fault",
]


class Recorder:
    def __init__(self, folder: Path, name: str, meta: dict):
        folder.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%H%M%S")
        self.path = folder / f"{stamp}_{name}.csv"
        self.meta_path = self.path.with_suffix(".json")
        self.meta = meta
        self.f = open(self.path, "w", newline="")
        self.f.write(",".join(CSV_COLUMNS) + "\n")
        self.rows = []
        self.t0 = None

    def add(self, sample: dict, t_s: float):
        row = dict(sample)
        row["t_s"] = round(t_s, 3)
        self.rows.append(row)
        self.f.write(",".join(_fmt(row.get(c)) for c in CSV_COLUMNS) + "\n")

    def close(self, extra: dict):
        self.f.close()
        self.meta.update(extra)
        self.meta_path.write_text(json.dumps(self.meta, indent=2, default=str))

    def arrays(self):
        return {c: np.array([np.nan if r.get(c) is None else r.get(c) for r in self.rows], dtype=float)
                for c in CSV_COLUMNS}


def _fmt(v):
    if v is None:
        return ""
    if isinstance(v, float):
        return "" if math.isnan(v) else f"{v:.4g}" if abs(v) < 1e4 else f"{v:.1f}"
    return str(v)


# ----------------------------------------------------------------------------- controller
FLAG_RUNNING, FLAG_CAL, FLAG_M1, FLAG_M2, FLAG_TORQUE = 1, 2, 4, 8, 16
FAULT_TEXT = ["", "emergency stop", "corset motor not answering", "arm motor not answering",
              "servo current too high", "supply voltage too low", "servo too hot",
              "corset overload", "arm stalled", "servo reported an error",
              "corset position lost (servo restarted?): set neutral again"]


class Controller:
    def __init__(self):
        self.s = load_settings()
        self.lock = threading.RLock()
        self.link: Optional[Link] = None
        self.adc_max = 4095
        self.ready_info = ""
        self.events = deque(maxlen=200)
        self.samples = deque(maxlen=CONTROL_HZ * 60 * 30)
        self.latest: dict = {}
        self.avg_L, self.avg_R = MovingAverage(), MovingAverage()
        self.avg_arm, self.avg_cload, self.avg_aload = MovingAverage(), MovingAverage(), MovingAverage()
        self.last_telemetry = 0.0
        self.fault_code, self.fault_text = 0, ""
        self.seq = 0
        self.sent = {}                  # seq -> (hr, arm_target_rpm)
        self.hr_now: Optional[float] = None
        self.was_running = False
        # sources
        self.source = "idle"            # idle | manual | watch
        self.watch_hr: Optional[float] = None
        self.watch_time = 0.0
        self.recorder: Optional[Recorder] = None
        self.rec_t0 = 0.0
        # trial queue
        self.queue: list = []
        self.qi = 0
        self.phase = "idle"             # idle | settle | run | rest
        self.phase_t0 = 0.0
        self.noise = Noise()
        self.results = deque(maxlen=50)
        self.last_trial_data: Optional[dict] = None
        threading.Thread(target=self._loop, daemon=True).start()
        threading.Thread(target=self._watch_loop, daemon=True).start()

    # ---------------------------------------------------------------- utilities
    def log(self, text):
        self.events.appendleft((datetime.now().strftime("%H:%M:%S"), text))

    @property
    def connected(self):
        return self.link is not None and self.link.alive

    def telemetry_ok(self):
        return self.connected and time.monotonic() - self.last_telemetry < 2.0

    def send(self, line):
        if self.connected:
            self.link.send(line)

    # ---------------------------------------------------------------- connection
    def connect(self, mode, target=""):
        self.disconnect()
        try:
            if mode == "sim":
                link = SimLink()
            elif mode == "usb":
                if not target:
                    raise ValueError("choose a serial port")
                link = SerialLink(target)
            else:
                if not target:
                    hits = discover()
                    if not hits:
                        raise ConnectionError("no garment answered on the network; enter its IP "
                                              "(shown on the Arduino's LED matrix / USB log)")
                    target = hits[0][0]
                    with self.lock:
                        self.s["wifi_host"] = target
                link = TcpLink(target)
        except Exception as e:
            self.log(f"Connect failed: {e}")
            return False, str(e)
        link.on_line = self._on_line
        self.ready_info = ""
        self.link = link
        for _ in range(3):
            link.send("?")
            t = time.monotonic()
            while time.monotonic() - t < 1.0 and not self.ready_info:
                time.sleep(0.05)
            if self.ready_info:
                break
        if not self.ready_info:
            self.log(f"{link.name}: connected but no READY answer (is garment_firmware uploaded?)")
        self.push_config()
        self.log(f"Connected: {link.name}")
        with self.lock:
            self.s["conn_mode"] = mode
            save_settings(self.s)
        return True, link.name

    def disconnect(self):
        if self.link:
            self.abort_trials("disconnect")
            self.stop_recording()
            self.send("N")
            time.sleep(0.05)
            self.link.close()
            self.log(f"Disconnected: {self.link.name}")
        self.link = None

    def push_config(self):
        s = self.s
        a, b = hex_rgb(s["led_color_a"]), hex_rgb(s["led_color_b"])
        depth = int(s["led_depth_pct"])
        if s.get("led_wave") == "brightness":     # one colour (A), brightness rises and falls
            b = a
        elif s.get("led_wave") == "colour":       # colour A <-> B at constant brightness
            depth = 0
        lines = [
            f"C,cs,{int(s['corset_speed_dps'] * STEPS_PER_REV / 360)}",
            f"C,ca,{int(s['corset_accel'])}",
            f"C,ct,{int(s['corset_torque_pct'] * 10)}",
            f"C,co,{int(s['corset_overload_pct'] * 10)}",
            f"C,am,{int(rpm_to_steps(s['arm_max_rpm']))}",
            f"C,aa,{int(s['arm_accel'])}",
            f"C,at,{int(s['arm_torque_pct'] * 10)}",
            f"C,la,{a[0]},{a[1]},{a[2]}", f"C,lb,{b[0]},{b[1]},{b[2]}",
            f"C,lv,{int(s['led_brightness'])}", f"C,lw,{int(s['led_wave_deg'])}",
            f"C,ld,{depth}", f"C,lm,{int(s['led_max_ma'])}",
            f"C,lo,{int(bool(s['led_on']))}",
            f"C,si,{int(s['max_servo_ma'])}", f"C,sv,{int(round(s['min_voltage'] * 10))}",
            f"C,st,{int(s['max_temp_c'])}", f"C,wd,{int(s['watchdog_ms'])}",
            f"C,tp,{1000 // CONTROL_HZ}",
            f"C,fp,{ {'external': 0, 'pullup': 1, 'analog': 2}.get(s['fsr_source'], 1)}",
        ]
        lines.append(f"C,cv,{int(s['corset_travel']) if s['corset_calibrated'] else 0}")
        for ln in lines:
            self.send(ln)
            time.sleep(0.01)

    def update_settings(self, new: dict):
        with self.lock:
            self.s.update(new)
            save_settings(self.s)
        self.push_config()

    # ---------------------------------------------------------------- incoming
    def _on_line(self, line):
        if not line:
            return
        if line.startswith("T,"):
            self._on_telemetry(line)
        elif line.startswith("READY"):
            self.ready_info = line
            kv = dict(t.split("=", 1) for t in line.split() if "=" in t)
            if "ADCMAX" in kv:
                self.adc_max = int(kv["ADCMAX"])
            if "CAL" not in kv:
                self.log("Firmware is out of date for multi-turn corset: upload garment_firmware.ino again")
            elif kv["CAL"] == "1":
                self._neutral_from_arduino(int(kv["CN"]))
            for tok in line.split():
                if tok == "FAULT=0":
                    self.fault_code, self.fault_text = 0, ""
            self.log(line)
        elif line.startswith("FAULT,"):
            _, code, text = (line.split(",", 2) + ["", ""])[:3]
            self.fault_code, self.fault_text = int(code or 0), text
            self.log(f"FAULT: {text}")
            self.abort_trials(f"fault: {text}")
        elif line.startswith("OK NEUTRAL"):
            self._neutral_from_arduino(int(line.split()[2]))
            self.log(f"Corset neutral set at {self.s['corset_neutral']} steps (until the servo loses power)")
        elif line.startswith("ERR") or line.startswith("WIFI"):
            self.log(line)

    def _neutral_from_arduino(self, pos):
        with self.lock:
            self.s["corset_neutral"] = int(pos)
            self.s["corset_max"] = int(pos) + int(self.s["corset_travel"])
            save_settings(self.s)

    def neutral_ok(self):
        """Neutral has been set since the corset servo powered up (the Arduino's flag)."""
        return self.telemetry_ok() and bool(self.latest.get("flags", 0) & FLAG_CAL)

    def _on_telemetry(self, line):
        p = line.split(",")
        if len(p) != 21:
            return
        try:
            v = [int(x) for x in p[1:]]
        except ValueError:
            return
        (ms, seq, aL10, aR10, p1, s1, l1, i1, p2, s2, l2, i2, volt, t1, t2,
         goal, armcmd, ledlim, flags, fault) = v
        s = self.s
        aL = aL10 / 10 if aL10 >= 0 else None
        aR = aR10 / 10 if aR10 >= 0 else None
        rL, rR = adc_to_kohm(aL, self.adc_max, s, "L"), adc_to_kohm(aR, self.adc_max, s, "R")
        fL_raw, fR_raw = kohm_to_force(rL, s), kohm_to_force(rR, s)
        fL, fR = self.avg_L(fL_raw, s["force_avg_n"]), self.avg_R(fR_raw, s["force_avg_n"])
        fmax_raw, fmax = _strict_max(fL_raw, fR_raw), _strict_max(fL, fR)
        oL, oR = is_over_range(fL_raw, s), is_over_range(fR_raw, s)
        arm_sign = -1 if s["arm_reverse"] else 1
        hr_set = self.hr_now
        sent = self.sent.get(seq)
        sample = {
            "t": time.monotonic(), "arduino_ms": ms,
            "hr_set_bpm": hr_set, "hr_applied_bpm": sent[0] if sent and flags & FLAG_RUNNING else None,
            "adc_L": aL, "adc_R": aR, "R_L_kohm": rL, "R_R_kohm": rR,
            "force_L_N": fL, "force_R_N": fR, "force_max_N": fmax,
            "force_L_raw_N": fL_raw, "force_R_raw_N": fR_raw, "force_max_raw_N": fmax_raw,
            "force_L_over": oL, "force_R_over": oR, "force_max_over": int(oL or oR),
            "corset_target_deg": corset_deg(corset_goal_steps(hr_set, s), s) if hr_set else 0.0,
            "corset_goal_deg": corset_deg(goal, s), "corset_pos_deg": corset_deg(p1, s),
            "corset_pos_steps": p1, "corset_load_pct": l1 / 10, "corset_current_mA": i1 * CURRENT_MA_PER_UNIT,
            "arm_target_rpm": arm_rpm_command(hr_set, s) if hr_set else 0.0,
            "arm_cmd_rpm": steps_to_rpm(armcmd) * arm_sign, "arm_speed_rpm": steps_to_rpm(s2) * arm_sign,
            "arm_load_pct": l2 / 10, "arm_current_mA": i2 * CURRENT_MA_PER_UNIT,
            # moving averages for the plots (the raw columns stay as measured, results use the raw ones)
            "arm_speed_avg_rpm": self.avg_arm(steps_to_rpm(s2) * arm_sign, s["motor_avg_n"]),
            "corset_load_avg_pct": self.avg_cload(l1 / 10, s["motor_avg_n"]),
            "arm_load_avg_pct": self.avg_aload(l2 / 10, s["motor_avg_n"]),
            "supply_V": volt / 10, "corset_temp_C": t1, "arm_temp_C": t2,
            "led_period_ms": led_period_ms(hr_set, s) if hr_set else 0, "led_limit_pct": ledlim,
            "fault": fault, "flags": flags, "arm_req_rpm": arm_rpm_requested(hr_set, s) if hr_set else 0.0,
        }
        with self.lock:
            self.latest = sample
            self.last_telemetry = sample["t"]
            self.samples.append(sample)
            if fault != self.fault_code:
                self.fault_code = fault
                self.fault_text = FAULT_TEXT[fault] if 0 < fault < len(FAULT_TEXT) else ""
            if self.recorder:
                self.recorder.add(sample, sample["t"] - self.rec_t0)

    # ---------------------------------------------------------------- commands
    def estop(self):
        self.abort_trials("emergency stop")
        self.source = "idle"
        self.send("X")
        self.log("EMERGENCY STOP")

    def reset_fault(self):
        self.send("R")
        self.fault_code, self.fault_text = 0, ""
        time.sleep(0.3)
        self.push_config()
        self.log("Fault reset requested")

    def go_neutral(self):
        self.source = "idle"
        self.send("N")

    def torque(self, on):
        if self._busy():
            return "Stop the trial / live source first"
        self.send(f"TQ,{1 if on else 0}")
        return ""

    def jog(self, deg):
        if self._busy():
            return "Stop the trial / live source first"
        self.send(f"J,{int(round(deg * STEPS_PER_REV / 360))}")
        return ""

    def _busy(self):
        return self.phase != "idle" or self.source != "idle"

    def calibrate_pullup(self, side, known_ohms):
        """Average the last second of raw ADC with a known resistor in place of the sensor."""
        if not self.telemetry_ok():
            return "No telemetry: connect first"
        if self.s["fsr_source"] == "external":
            return "Set 'Divider resistor' to one of the internal pull-up options first"
        vals = [x[f"adc_{side}"] for x in self.window(1.0) if x.get(f"adc_{side}") is not None]
        if len(vals) < 5:
            return "Not enough readings yet"
        adc = sum(vals) / len(vals)
        rp = pullup_from_known(adc, self.adc_max, known_ohms)
        if not 3000 <= rp <= 200000:
            return (f"Got {rp:.0f} ohm (ADC {adc:.0f}): not plausible. Is the known resistor fitted between "
                    f"{'A0' if side == 'L' else 'A1'} and GND (and the D2/D3 jumper in place if you use those)?")
        with self.lock:
            self.s[f"fsr_pullup_{side}"] = round(rp)
            self.s[f"fsr_pullup_cal_{side}"] = True
            save_settings(self.s)
        self.log(f"{'Left' if side == 'L' else 'Right'} pull-up = {rp / 1000:.1f} kOhm "
                 f"(ADC {adc:.0f} with {known_ohms:.0f} ohm)")
        return ""

    def present_corset_steps(self):
        return self.latest.get("corset_pos_steps") if self.telemetry_ok() else None

    def set_neutral_here(self):
        if self._busy():
            return "Stop the trial / live source first"
        if not self.telemetry_ok():
            return "No telemetry: connect first"
        if self.fault_code:
            return "Reset the fault first"
        self.send("NEUTRAL")              # the Arduino answers OK NEUTRAL <pos>, handled in _on_line
        return ""

    def set_max_here(self):
        if self._busy():
            return "Stop the trial / live source first"
        pos = self.present_corset_steps()
        if pos is None:
            return "No telemetry: connect first"
        if not self.neutral_ok():
            return "Set neutral first (needed after every power-up)"
        travel = pos - self.s["corset_neutral"]
        if abs(travel) > CORSET_MAX_TRAVEL:
            return f"Travel {steps_to_deg(abs(travel)):.0f} deg is beyond the {steps_to_deg(CORSET_MAX_TRAVEL):.0f} deg limit"
        if abs(travel) < 20:
            return "Max is (almost) the same as neutral: jog tighter first"
        with self.lock:
            self.s["corset_travel"] = int(travel)
            self.s["corset_max"] = int(pos)
            self.s["corset_calibrated"] = True
            save_settings(self.s)
        self.push_config()
        self.send("N")                    # back to neutral, ready for a trial
        self.log(f"Corset max set: {steps_to_deg(abs(travel)):.0f} deg of travel ({abs(travel) / STEPS_PER_REV:.2f} turns); "
                 f"returning to neutral")
        return ""

    def set_source(self, source):
        if self.phase != "idle" and source != "idle":
            return "A trial is running"
        if source != "idle" and not self.neutral_ok():
            self.log("Warning: corset neutral not set since power-up, the corset motor will hold still")
        self.source = source
        if source == "idle":
            self.send("N")
        return ""

    # ---------------------------------------------------------------- recording
    def data_folder(self):
        d = Path(self.s["data_dir"])
        if not d.is_absolute():
            d = HERE / d
        return d / datetime.now().strftime("%Y-%m-%d")

    def _meta(self, trial: Optional[Trial], kind):
        return {"kind": kind, "label": self.s.get("label", ""), "started": datetime.now().isoformat(),
                "trial": None if trial is None else {"name": trial.label, "duration_s": trial.duration,
                                                     **trial.params},
                "settle_s": self.s["settle_s"], "noise_bpm": self.s["noise_bpm"],
                "connection": self.link.name if self.link else None,
                "firmware": self.ready_info, "settings": dict(self.s)}

    def start_recording(self):
        if self.recorder:
            return ""
        if not self.telemetry_ok():
            return "No telemetry: connect first"
        name = f"live_{self.source}" + (f"_{self.s['label']}" if self.s["label"] else "")
        with self.lock:
            self.recorder = Recorder(self.data_folder(), _safe(name), self._meta(None, f"live_{self.source}"))
            self.rec_t0 = time.monotonic()
        self.log(f"Recording to {self.recorder.path.name}")
        return ""

    def stop_recording(self, extra=None):
        with self.lock:
            rec, self.recorder = self.recorder, None
        if rec:
            rec.close(extra or {"ended": datetime.now().isoformat()})
            self.log(f"Saved {rec.path}")
        return rec

    # ---------------------------------------------------------------- trials
    def start_trials(self, kind):
        if self.phase != "idle":
            return "Trials are already running"
        if not self.telemetry_ok():
            return "Not connected (no telemetry)"
        if self.fault_code:
            return f"Fault active ({self.fault_text or self.fault_code}): reset first"
        try:
            trials = build_trials(kind, self.s)
        except ValueError as e:
            return f"Trial settings: {e}"
        if not self.neutral_ok():
            return "Corset neutral not set since power-up: Corset calibration → Set neutral here"
        if not self.s["corset_calibrated"]:
            self.log("Warning: corset max not set, the corset motor will not move")
        self.stop_recording()
        self.source = "idle"
        with self.lock:
            self.queue, self.qi = trials, 0
            self._begin_trial()
        total = sum(t.duration + self.s["settle_s"] + self.s["rest_between_s"] for t in trials)
        self.log(f"Started {len(trials)} {kind} trial(s), about {total / 60:.1f} min")
        return ""

    def _begin_trial(self):
        t = self.queue[self.qi]
        name = t.label + (f"_{self.s['label']}" if self.s["label"] else "")
        with self.lock:
            self.recorder = Recorder(self.data_folder(), _safe(name), self._meta(t, t.kind))
            self.rec_t0 = time.monotonic() + self.s["settle_s"]      # t = 0 at the end of settling
        self.noise = Noise(seed=int(time.time()))
        self.phase, self.phase_t0 = ("settle" if self.s["settle_s"] > 0 else "run"), time.monotonic()
        self.log(f"Trial {self.qi + 1}/{len(self.queue)}: {t.label}")

    def _finish_trial(self, aborted=False, reason=""):
        t = self.queue[self.qi] if self.queue else None
        rec = self.recorder
        with self.lock:
            self.recorder = None
        if rec is None or t is None:
            return
        metrics = {}
        data = rec.arrays()
        if not aborted:
            try:
                metrics = analysis.analyze(t, data, self.s)
            except Exception as e:          # analysis must never lose the data
                metrics = {"error": str(e)}
        rec.close({"ended": datetime.now().isoformat(), "aborted": aborted, "reason": reason,
                   "metrics": metrics})
        self.last_trial_data = {"name": t.label, "data": data, "kind": t.kind, "params": t.params}
        result = {"time": datetime.now().strftime("%H:%M:%S"), "trial": t.label,
                  "status": "aborted" if aborted else "done", "file": str(rec.path), **analysis.flat(metrics)}
        self.results.appendleft(result)
        analysis.append_summary(rec.path.parent.parent / "summary.csv", result)
        self.log(f"{'Aborted' if aborted else 'Saved'} {rec.path.name}")

    def abort_trials(self, reason="aborted"):
        with self.lock:
            if self.phase == "idle":
                return
            if self.phase in ("settle", "run"):
                self._finish_trial(aborted=True, reason=reason)
            self.queue, self.phase, self.hr_now = [], "idle", None
        self.send("N")
        self.log(f"Trials stopped ({reason}), corset returning to neutral")

    def trial_status(self):
        if self.phase == "idle":
            return None
        t = self.queue[self.qi]
        el = time.monotonic() - self.rec_t0
        return {"index": self.qi + 1, "count": len(self.queue), "name": t.label, "phase": self.phase,
                "t": el, "duration": t.duration,
                "rest_left": self.s["rest_between_s"] - (time.monotonic() - self.phase_t0)
                if self.phase == "rest" else 0}

    # ---------------------------------------------------------------- 20 Hz loop
    def _current_hr(self, now):
        if self.phase in ("settle", "run"):
            t = self.queue[self.qi]
            tt = now - self.rec_t0
            if self.phase == "settle" and tt >= 0:
                self.phase = "run"
            if self.phase == "run" and tt >= t.duration:
                self._finish_trial()
                self.send("N")
                if self.qi + 1 >= len(self.queue):
                    self.queue, self.phase = [], "idle"
                    self.log("All trials finished, garment back to neutral")
                else:
                    self.phase, self.phase_t0 = "rest", now
                return None
            hr = t.fn(max(0.0, tt))
            if self.phase == "run":
                hr += self.noise.step(self.s["noise_bpm"], 1 / CONTROL_HZ)
            return max(30.0, min(220.0, hr))
        if self.phase == "rest":
            if now - self.phase_t0 >= self.s["rest_between_s"]:
                self.qi += 1
                if self.qi < len(self.queue):
                    self._begin_trial()
                else:
                    self.queue, self.phase = [], "idle"
                    self.log("All trials finished")
            return None
        if self.source == "manual":
            return float(self.s["manual_hr"])
        if self.source == "watch":
            if self.watch_hr and time.time() - self.watch_time < 20:
                return self.watch_hr
            return None
        return None

    def _loop(self):
        period = 1 / CONTROL_HZ
        nxt = time.monotonic()
        last_ping = 0.0
        while True:
            now = time.monotonic()
            try:
                with self.lock:
                    hr = self._current_hr(now)
                    self.hr_now = hr
                if hr is not None and self.connected and not self.fault_code:
                    s = self.s
                    goal = corset_offset_steps(hr, s) if s["corset_calibrated"] else 0
                    rpm = arm_rpm_command(hr, s)
                    spd = int(round(rpm_to_steps(rpm))) * (-1 if s["arm_reverse"] else 1)
                    self.seq = (self.seq + 1) % 1_000_000
                    self.sent[self.seq] = (hr, rpm)
                    self.sent.pop(self.seq - 200, None)
                    self.send(f"S,{self.seq},{goal},{spd},{led_period_ms(hr, s)}")
                    self.was_running = True
                else:
                    if self.was_running:
                        self.send("N")
                        self.was_running = False
                    if now - last_ping > 0.5:
                        self.send("P")
                        last_ping = now
                if self.link is not None and not self.link.alive:
                    self.log(f"Connection lost: {self.link.name}")
                    self.abort_trials("connection lost")
                    self.stop_recording()
                    self.link = None
            except Exception as e:
                self.log(f"Control loop error: {e}")
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
            if time.monotonic() - nxt > 1:
                nxt = time.monotonic()

    # ---------------------------------------------------------------- smartwatch (Firebase)
    def _watch_loop(self):
        while True:
            time.sleep(0.5)
            if self.source != "watch" or not self.s["firebase_url"]:
                continue
            url = self.s["firebase_url"].rstrip("/")
            if not url.endswith(".json"):
                url += "/readings/heartRate/latest.json"
            try:
                import requests
                d = requests.get(url, timeout=3).json() or {}
                v = float(d.get("value"))
                if 25 <= v <= 230:
                    if v != self.watch_hr:
                        self.watch_time = time.time()
                    self.watch_hr = v
            except Exception:
                pass

    # ---------------------------------------------------------------- charts
    def window(self, seconds):
        with self.lock:
            if not self.samples:
                return []
            cut = self.samples[-1]["t"] - seconds
            out = []
            for smp in reversed(self.samples):
                if smp["t"] < cut:
                    break
                out.append(smp)
        out.reverse()
        return out


def _strict_max(a, b):
    """Max of both sides; unknown (nan) if either side has no valid reading, so a faulty or missing
    sensor can never make the max look smaller than it is."""
    if any(x is None or not math.isfinite(x) for x in (a, b)):
        return float("nan")
    return max(a, b)


def _safe(name):
    return "".join(c if c.isalnum() or c in "-_." else "_" for c in name)
