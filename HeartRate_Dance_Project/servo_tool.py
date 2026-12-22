"""
servo_tool.py -- find and set up Feetech STS3215 servos through the bus servo adapter's USB port.

Set the adapter's jumper to B (USB), plug the adapter's USB-C into the Mac, keep the 7.4 V battery on.
(Put the jumper back on A afterwards, for the Arduino.)

    python servo_tool.py ports                  list serial ports
    python servo_tool.py scan                   which IDs answer, at which baud rate, and their settings
    python servo_tool.py set-id 1 2             change the servo with ID 1 to ID 2  (ONLY ONE servo connected!)
    python servo_tool.py set-baud 1 1000000     change servo 1's baud rate (the garment firmware uses 1000000)
    python servo_tool.py multiturn 1            put servo 1 in multi-turn position mode (angle limits 0/0)

Add --port /dev/cu.xxx if more than one serial port is found.
"""

import argparse
import sys
import time

import serial
from serial.tools import list_ports

BAUDS = [1000000, 500000, 250000, 128000, 115200, 76800, 57600, 38400]   # STS baud register 0..7
REG_ID, REG_BAUD, REG_MODE, REG_TORQUE, REG_LOCK = 0x05, 0x06, 0x21, 0x28, 0x37
REG_POS, REG_VOLT, REG_TEMP, REG_MODEL = 0x38, 0x3E, 0x3F, 0x03
REG_MIN_ANGLE = 0x09
MODES = {0: "position", 1: "wheel (speed)", 2: "PWM", 3: "step"}


def packet(sid, instr, params=b""):
    body = bytes([sid, len(params) + 2, instr]) + bytes(params)
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


def parse_reply(buf, sid, sent):
    """First valid status packet from `sid` in buf (skips an echo of what we sent): (error, data) or None."""
    i = 0
    while True:
        i = buf.find(b"\xff\xff", i)
        if i < 0 or i + 4 > len(buf):
            return None
        rid, ln = buf[i + 2], buf[i + 3]
        end = i + 4 + ln
        if rid == 0xFF or ln < 2 or end > len(buf):
            i += 1
            continue
        pkt = buf[i:end]
        if pkt == sent:
            i = end
            continue
        if rid == sid and (~sum(pkt[2:-1])) & 0xFF == pkt[-1]:
            return pkt[4], pkt[5:-1]
        i += 1


class Bus:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0)

    def set_baud(self, baud):
        self.ser.baudrate = baud

    def transact(self, sid, instr, params=b"", timeout=0.02):
        sent = packet(sid, instr, params)
        self.ser.reset_input_buffer()
        self.ser.write(sent)
        buf, end = b"", time.monotonic() + timeout
        while time.monotonic() < end:
            buf += self.ser.read(64)
            r = parse_reply(buf, sid, sent)
            if r:
                return r
        return None

    def ping(self, sid):
        return self.transact(sid, 0x01) is not None

    def read(self, sid, addr, n):
        r = self.transact(sid, 0x02, bytes([addr, n]), timeout=0.05)
        return r[1] if r and len(r[1]) == n else None

    def write(self, sid, addr, data):
        return self.transact(sid, 0x03, bytes([addr]) + bytes(data), timeout=0.05) is not None


def pick_port(arg):
    if arg:
        return arg
    ports = [p for p in list_ports.comports() if p.device.startswith(("/dev/cu.", "COM", "/dev/ttyUSB", "/dev/ttyACM"))
             and "Bluetooth" not in p.device and "debug-console" not in p.device]
    if len(ports) == 1:
        return ports[0].device
    print("Choose the adapter's port with --port. Found:" if ports else "No serial ports found. Is the adapter plugged in?")
    for p in ports:
        print(f"  {p.device}   {p.description}")
    sys.exit(1)


def info(bus, sid):
    out = [f"ID {sid:3d}"]
    model = bus.read(sid, REG_MODEL, 2)
    if model:
        out.append(f"model {model[0] | model[1] << 8}")
    b = bus.read(sid, REG_BAUD, 1)
    if b:
        out.append(f"baud setting {BAUDS[b[0]] if b[0] < len(BAUDS) else b[0]}")
    lim = bus.read(sid, REG_MIN_ANGLE, 4)
    if lim:
        lo, hi = lim[0] | lim[1] << 8, lim[2] | lim[3] << 8
        out.append("angle limits 0/0 = MULTI-TURN" if lo == hi == 0 else f"angle limits {lo}-{hi} (single turn)")
    m = bus.read(sid, REG_MODE, 1)
    if m:
        out.append(f"mode {MODES.get(m[0], m[0])}")
    pos = bus.read(sid, REG_POS, 2)
    if pos:
        out.append(f"position {pos[0] | pos[1] << 8}")
    v = bus.read(sid, REG_VOLT, 2)
    if v:
        out.append(f"{v[0] / 10:.1f} V, {v[1]} °C")
    return "  ".join(out)


def cmd_scan(port, ids):
    bus = Bus(port, BAUDS[0])
    found_any = False
    for baud in BAUDS:
        bus.set_baud(baud)
        time.sleep(0.05)
        print(f"{baud:>8} baud: ", end="", flush=True)
        found = [i for i in ids if bus.ping(i)]
        print(", ".join(map(str, found)) if found else "-")
        for i in found:
            print("          " + info(bus, i))
        found_any |= bool(found)
    if not found_any:
        print("\nNothing answered. Check: jumper on B (USB), 7.4 V on, servo cable seated.\n"
              "If both servos are connected and still both ID 1, their answers collide: connect one at a time.")
    else:
        print("\nThe garment needs: corset = ID 1, arm = ID 2, both at 1000000 baud.")


def find_baud(bus, sid):
    for baud in BAUDS:
        bus.set_baud(baud)
        time.sleep(0.03)
        if bus.ping(sid):
            return baud
    return None


def cmd_set_id(port, old, new):
    if not (0 <= new <= 253) or old == new:
        sys.exit("New ID must be 0-253 and different from the old one.")
    bus = Bus(port, BAUDS[0])
    baud = find_baud(bus, old)
    if baud is None:
        sys.exit(f"No servo answers as ID {old}.")
    if bus.ping(new):
        sys.exit(f"ID {new} is already taken on this bus.")
    others = [i for i in range(0, 254) if i != old and bus.ping(i)]
    if others:
        sys.exit(f"Other servos answer too (IDs {others}). Connect ONLY the servo you want to change.")
    bus.write(old, REG_LOCK, [0])                        # unlock EEPROM
    bus.write(old, REG_ID, [new])
    time.sleep(0.05)
    bus.write(new, REG_LOCK, [1])                        # lock again (it now answers as the new ID)
    print(f"ID {old} -> {new}: " + ("OK" if bus.ping(new) else "no answer as the new ID, run scan"))


def cmd_multiturn(port, sid):
    bus = Bus(port, BAUDS[0])
    if find_baud(bus, sid) is None:
        sys.exit(f"No servo answers as ID {sid}.")
    bus.write(sid, REG_TORQUE, [0])
    bus.write(sid, REG_LOCK, [0])
    bus.write(sid, REG_MIN_ANGLE, [0, 0, 0, 0])
    bus.write(sid, REG_LOCK, [1])
    time.sleep(0.05)
    lim = bus.read(sid, REG_MIN_ANGLE, 4)
    print(f"ID {sid}: " + ("multi-turn OK" if lim == bytes(4) else f"angle limits still {list(lim) if lim else '?'}"))


def cmd_set_baud(port, sid, baud):
    if baud not in BAUDS:
        sys.exit(f"Baud must be one of {BAUDS}")
    bus = Bus(port, BAUDS[0])
    cur = find_baud(bus, sid)
    if cur is None:
        sys.exit(f"No servo answers as ID {sid}.")
    bus.write(sid, REG_LOCK, [0])
    bus.write(sid, REG_BAUD, [BAUDS.index(baud)])
    time.sleep(0.05)
    bus.set_baud(baud)
    time.sleep(0.05)
    bus.write(sid, REG_LOCK, [1])
    print(f"ID {sid}: {cur} -> {baud} baud: " + ("OK" if bus.ping(sid) else "no answer at the new rate, run scan"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ports")
    sc = sub.add_parser("scan")
    sc.add_argument("--max-id", type=int, default=20, help="highest ID to try (default 20; 253 = all)")
    si = sub.add_parser("set-id")
    si.add_argument("old", type=int)
    si.add_argument("new", type=int)
    mt = sub.add_parser("multiturn")
    mt.add_argument("id", type=int)
    sb = sub.add_parser("set-baud")
    sb.add_argument("id", type=int)
    sb.add_argument("baud", type=int)
    a = ap.parse_args()
    if a.cmd == "ports":
        for p in list_ports.comports():
            print(f"{p.device}   {p.description}")
        return
    port = pick_port(a.port)
    print(f"Port {port}")
    if a.cmd == "scan":
        cmd_scan(port, range(0, a.max_id + 1))
    elif a.cmd == "set-id":
        cmd_set_id(port, a.old, a.new)
    elif a.cmd == "multiturn":
        cmd_multiturn(port, a.id)
    else:
        cmd_set_baud(port, a.id, a.baud)


if __name__ == "__main__":
    main()
