#!/usr/bin/env python3
# This file is part of RB.
#
# Copyright (C) 2026 XIAPROJECTS SRL
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU Affero General Public License as published
# by the Free Software Foundation, version 3.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
# GNU Affero General Public License for more details.
#
# You should have received a copy of the GNU Affero General Public License
# along with this program. If not, see <https://www.gnu.org/licenses/>.
#
"""Send every $RBCMD to a flight simulator board, and check the answer and the effect.

  tools/test_commands.py PORT --settings COPY                  the short part, 1.5 minutes, at any time
  tools/test_commands.py PORT --settings COPY --part circuit   one whole circuit, 12.5 minutes: MAGSWING, MAGCAL,START, MAGALIGN
  tools/test_commands.py PORT --settings COPY --part level     the first 8 minutes of a circuit: MAGCAL,LEVEL and MAGCAL,GROUND
  ... --reset                                                  at the end also RESET,ALL, then every setting written back

Only for the image RB-11-C3-SIM-BENCH, or for build/host-tests/rb11_sim --flight on a PC. It refuses a real node.

The node cannot tell most of its settings, so COPY is needed to leave them as they were: a copy of the settings
area, read with

  esptool.py --chip esp32c3 -p PORT read_flash 0x200000 0x6000 COPY

This only reads, but it restarts the board: a circuit begins then, the right moment for the two long parts. At any
other time they wait for the next one. --assume-defaults in place of --settings: the firmware's defaults are left.

At the end, also after Ctrl-C, the settings are written back and checked. Exit code: 0 all passed, 1 something failed or
was not restored, 2 not started, 130 stopped by hand and restored.
"""
import argparse
import fcntl
import math
import os
import select
import signal
import statistics
import struct
import sys
import termios
import time
import tty

from rb11 import checksum, is_gnss, parse

IMAGE = "RB-11-C3-SIM-BENCH"
PROBES = ("EGT1", "EGT2", "EGT3", "EGT4", "CHT1", "CHT2", "CHT3", "CHT4", "OAT")
TEXT_MAX = 62  # of $RBDIA
DEFAULTS = {"PANEL": "0,0,0", "FILT": "3,10,5", "BAROADJ": "0", "IASFILT": "4", "GPSBAUD": "9600", "MAGVAR": "0",
            "MAGDIP": "60", "MAGFILT": "3", "MAGMOUNT": "0", **{f"TCCAL,{p}": "1,0" for p in PROBES}}
COMPASS = ("MAG", "AXIS", "MAGCAL", "MAGSWING", "MAGOFS", "MAGMOUNT", "MAGALIGN")

# ---- The simulated flight: rs_sim_circuit() of components/rs_sim/src/rs_sim_flight.c ---------------------------------

LEGS = (  # seconds, km/h, ft, turn
    (20, 0, 500, 0), (8, 0, 500, 90), (10, 0, 500, 0), (8, 0, 500, 90), (10, 0, 500, 0), (8, 0, 500, 90), (10, 0, 500, 0),
    (8, 0, 500, 90), (15, 0, 500, 0), (12, 20, 500, 0), (10, 20, 500, 0), (12, 0, 500, 0), (22, 110, 500, 0),
    (14, 130, 650, 0), (62.35, 150, 1500, 0), (22, 150, 1700, -90), (15, 160, 1900, 0), (23, 170, 2150, -90),
    (20, 180, 2500, 0), (70, 180, 2500, 360), (15, 180, 2500, 0), (70, 180, 2500, -360), (15, 180, 2500, 0),
    (60, 170, 1500, 0), (23, 150, 1400, -90), (17.9, 140, 1200, 0), (22, 130, 1000, -90), (72.6, 115, 520, 0),
    (6, 100, 500, 0), (20, 20, 500, 0), (10, 20, 500, 0), (12, 0, 500, 0), (15, 0, 500, 0))
LAP = sum(leg[0] for leg in LEGS)
PARKED = LAP - 15  # the engine stops, and 35 s without moving begin


def smooth(u):
    u = max(0.0, min(1.0, u))
    return u * u * (3 - 2 * u)


def truth(t):
    """roll, pitch, heading, altitude (ft), speed (km/h) of the flight at t seconds from power-on."""
    t = max(0.0, t) % LAP
    kmh0, ft0, heading = 0, 500, 0.0
    for seconds, kmh, ft, turn in LEGS:
        if t < seconds:
            break
        t -= seconds
        kmh0, ft0, heading = kmh, ft, heading + turn
    part = smooth(t / seconds)
    v = (kmh0 + (kmh - kmh0) * part) / 3.6
    climb = (ft - ft0) * 0.3048 * 6 * (t / seconds) * (1 - t / seconds) / seconds
    rate = 0.0
    if turn:
        roll_in, left = min(8.0, seconds / 2), seconds - t
        most = turn / (seconds - roll_in)
        rate = most * smooth(min(t, left) / roll_in)

        def area(u):
            return u ** 3 - u ** 4 / 2
        heading += (most * roll_in * area(t / roll_in) if t < roll_in else
                    turn - most * roll_in * area(left / roll_in) if left < roll_in else most * (t - roll_in / 2))
    air = smooth((v * 3.6 - 90) / 30)
    roll = air * math.degrees(math.atan(v * math.radians(rate) / 9.81))
    pitch = air * (math.degrees(math.asin(climb / v)) + 5000 / (v * v)) if air > 0 else 0.0
    return roll, pitch, heading % 360, ft0 + (ft - ft0) * part, v * 3.6


def static_inhg(altitude_ft):
    return 1013.25 * (1 - altitude_ft / 145366.45) ** (1 / 0.190284) / 33.8639


def diff(a, b):
    return (a - b + 180) % 360 - 180


# ---- The settings in the copy -------------------------------------------------------------------------------------------


def blobs(copy):
    """{key: bytes} of the blobs in an NVS partition. Each is far smaller than a page, so in one piece."""
    out = {}
    for page in (copy[p:p + 4096] for p in range(0, len(copy), 4096)):
        i = 0
        while i < 126:
            entry = page[64 + 32 * i:96 + 32 * i]
            if page[32 + i // 4] >> 2 * (i % 4) & 3 != 2:  # empty or erased
                i += 1
                continue
            if entry[1] == 0x42:
                size, = struct.unpack("<H", entry[24:26])
                out[entry[8:24].split(b"\0")[0].decode("ascii")] = page[96 + 32 * i:96 + 32 * i + size]
            i += max(1, entry[2])
    return out


def settings_in(path):
    """The commands that write the stored settings, and the compass calibration as numbers (None: none stored)."""
    with open(path, "rb") as f:
        stored = blobs(f.read())
    found, cal = dict(DEFAULTS), None
    if "sim" in stored:  # rs_settings_t
        v = struct.unpack("<HH3b3BhB3xI6fB3xfHBBB3x4f3bB", stored["sim"])
        if v[0] != 3:
            raise ValueError(f"settings version {v[0]}, this tool knows 3")
        found.update({"PANEL": "{},{},{}".format(*v[2:5]), "FILT": "{},{},{}".format(*v[5:8]), "BAROADJ": str(v[8]),
                      "IASFILT": str(v[9]), "GPSBAUD": str(v[10]), "MAGMOUNT": str(v[21]), "MAGFILT": str(v[22]),
                      "MAGVAR": f"{v[25]:.7g}", "MAGDIP": f"{v[26]:.7g}"})
        cal = v[11:17] + (v[20],) if v[17] else None
    if "simems" in stored:  # rs_ems_settings_t
        v = struct.unpack("<HH18f", stored["simems"])
        found.update({f"TCCAL,{p}": f"{v[2 + k]:.7g},{v[11 + k]:.7g}" for k, p in enumerate(PROBES)})
    return found, cal


# ---- The board ----------------------------------------------------------------------------------------------------------


class NotStarted(Exception):
    pass


def frame(body):
    return f"${body}*{checksum(body):02X}\r\n".encode("ascii")


def echo(body):
    """The text of the $RBDIA that confirms it."""
    return f" {body} {checksum(body):02X}".replace(",", ";")[:TEXT_MAX]


class Board:
    def __init__(self, port):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
        fcntl.ioctl(self.fd, termios.TIOCEXCL)  # a second reader would take half of the lines
        tty.setraw(self.fd)
        try:  # DTR on, RTS off: the other way round resets the chip
            fcntl.ioctl(self.fd, termios.TIOCMBIS, struct.pack("I", termios.TIOCM_DTR))
            fcntl.ioctl(self.fd, termios.TIOCMBIC, struct.pack("I", termios.TIOCM_RTS))
        except OSError:
            pass  # a pseudo terminal has no modem lines
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.buf, self.first = b"", True
        self.seen = []  # (time, name, values)
        self.bad = 0
        self.hello = None
        self.power_on = None  # by our clock
        self.touched = set()

    def close(self):
        try:
            fcntl.ioctl(self.fd, termios.TIOCNXCL)
        except OSError:
            pass
        os.close(self.fd)

    def pump(self, seconds, until=None):
        """Read for that long, or until until() is true."""
        end = time.monotonic() + seconds
        while (left := end - time.monotonic()) > 0 and not (until and until()):
            if not select.select([self.fd], [], [], min(left, 0.05))[0]:
                continue
            data = os.read(self.fd, 4096)
            if not data:
                raise OSError("the port is gone")
            self.buf += data
            now = time.monotonic()
            *lines, self.buf = self.buf.split(b"\n")
            for raw in lines:
                if self.first:  # opened in the middle of a sentence
                    self.first = False
                    continue
                try:
                    name, values = parse(raw.decode("ascii").rstrip("\r"))
                except ValueError:
                    self.bad += 1
                    continue
                self.seen.append((now, name, values))
                if name == "RBDSP":
                    self.hello = values
                    self.power_on = now - float(values[7])

    def flight(self, at=None):
        """Seconds from power-on."""
        return (time.monotonic() if at is None else at) - self.power_on

    def wait_calm(self, seconds):
        """Until no turn on the spot comes for that long: they are so fast (22 deg/s) that the heading is far behind."""
        def calm():
            now = self.flight()
            return all(abs(diff(truth(now + k / 2)[2], truth(now + k / 2 - 1)[2])) < 8 for k in range(math.ceil(seconds * 2) + 1))
        self.pump(10, calm)

    def wait_flight(self, t):
        self.pump(t - self.flight())

    def since(self, start, name):
        return [(at, v) for at, n, v in self.seen if n == name and at >= start]

    def said(self, start):
        """(level, component, text), without what the node says by itself."""
        own = ("SIMULATED", "loop max", "ok", "no fix", "fix", "axis ranges")
        return [tuple(v) for _, v in self.since(start, "RBDIA")
                if v[1] != "I2C" and not v[2].startswith(own) and v[2] != "no roll and pitch without GNSS"]

    def write(self, data):
        os.write(self.fd, data)
        termios.tcdrain(self.fd)

    def command(self, text, copies=1, wait=0.25):
        """Send it. (how often it was confirmed, the other messages)"""
        name = text.split(",")[0]
        self.touched.add(",".join(text.split(",")[:2]) if name == "TCCAL" else name)
        start, body = time.monotonic(), "RBCMD," + text

        def confirmations():
            return sum(v[2] == echo(body) for _, v in self.since(start, "RBDIA"))
        self.write(frame(body))
        self.pump(1.5, lambda: confirmations() >= copies)
        self.pump(wait)
        return confirmations(), [m for m in self.said(start) if m[2] != echo(body)]

    def calibration(self):
        """The two lines as (MAG, AXIS), the text after CALIBRATION="""
        _, said = self.command("CALIBRATION")
        return tuple(next((t.partition("=")[2] for _, c, t in said if c == name and "=" in t), None) for name in ("MAG", "AXIS"))

    # -- Measures on the stream, from start to now

    def values(self, start, name, field):
        return [v[field] for _, v in self.since(start, name)]

    def error(self, start, field):
        """Mean difference from the simulated flight, None if a value is missing."""
        name = "RBAIR" if field in ("static", "ias") else "RBATT"
        out = []
        for at, v in self.since(start, name):
            if v[field] is None:
                return None
            t = self.flight(at)  # the output filters lag
            if name == "RBAIR":
                p = truth(t - 0.25)
                out.append(v[field] - (static_inhg(p[3]) if field == "static" else p[4]))
            else:
                p = truth(t - 0.45)
                k = ("roll", "pitch", "compass").index(field)
                out.append(diff(v[field], p[k]))
        return statistics.fmean(out) if out else None

    def jitter(self, start, field):
        """Mean step from one $RBATT to the next: noise, without the slow movement of the flight"""
        v = [x for x in self.values(start, "RBATT", field) if x is not None]
        return statistics.fmean(abs(diff(diff(c, b), diff(b, a))) for a, b, c in zip(v, v[1:], v[2:])) if len(v) > 5 else None

    def empty(self, start, field):
        """True: empty in every $RBATT, False: filled in every one, None: neither."""
        v = [x is None for x in self.values(start, "RBATT", field)]
        return None if not v or (any(v) and not all(v)) else v[0]


# ---- The checks ---------------------------------------------------------------------------------------------------------


class Report:
    def __init__(self, board):
        self.board = board
        self.counts = {"PASS": 0, "FAIL": 0, "NOT SEEN": 0}

    def line(self, verdict, what, detail=""):
        self.counts[verdict] += 1
        serial = self.board.hello[4]
        text = f"{verdict:8} {self.board.flight() % LAP:6.1f}s  {what}" + (f": {detail}" if detail else "")
        print(text.replace(serial, "<serial>") if serial else text, flush=True)

    def check(self, what, ok, detail=""):
        self.line("PASS" if ok else "FAIL", what, detail)
        return ok

    def near(self, what, value, expected, tolerance, unit="deg"):
        self.check(what, value is not None and abs(value - expected) <= tolerance,
                   f"{'nothing' if value is None else f'{value:.3g}'} {unit}, expected {expected:.3g} within {tolerance:.3g}")

    def command(self, text, says=None, copies=1):
        """Confirmed, and followed by a message that contains says, or by none."""
        times, said = self.board.command(text, copies)
        texts = [f"{c} {t}" for _, c, t in said]
        ok = times == copies and (any(says in t for t in texts) if says else not texts)
        self.check(text, ok, ("" if times == copies else f"CONFIRMED {times} TIMES, expected {copies}; ") + ("; ".join(texts) or "confirmed"))
        return said


def wrong_lines(serial):
    """(why, the line without $ and checksum)"""
    last = "0" if serial[-1:] != "0" else "1"
    return [
        ("out of range", t) for t in (
            "PANEL,65,0,0", "FILT,26,0,0", "FILT,-1,0,0", "ATTRATE,1", "ATTRATE,101", "MAGOFS,181", "MAGVAR,91", "MAGDIP,86",
            "MAGFILT,21", "MAGMOUNT,48", "BAROADJ,501", "IASFILT,26", "GPSCOMP,2", "GPSBAUD,1200", "TCCAL,EGT1,1.51,0",
            "TCCAL,EGT1,1,101", "TCCAL,EGT5,1,0", "MAG,CALIBRATION=12;-8;20;9;46;51;0", "MAG,CALIBRATION=12;-8;20;48;46;51;2",
            "AXIS,CALIBRATION=1;2;4;2;1;-3;0;0", "AXIS,CALIBRATION=1;2;3;2;1;-3;51;0")
    ] + [
        ("value missing", t) for t in (
            "PANEL,5,0", "PANEL,,0,0", "FILT", "ATTRATE", "ATTRATE,", "MAGOFS", "MAGVAR,", "MAGCAL", "MAGSWING", "BAROADJ",
            "IASFILT,", "GPSCOMP", "GPSBAUD", "TCCAL,EGT1,1.2", "MAG,CALIBRATION=", "MAG,CALIBRATION=12;-8;20;48;46;51",
            "AXIS", "RESET", "RESET,ALL")
    ] + [
        ("not a value", t) for t in (
            "PANEL,1.5,0,0", "ATTRATE,5x", "MAGOFS,nan", "MAGCAL,ground", "MAGCAL,OFF", "MAGSWING,STOP", "PANEL,5,0,0,0",
            "CAGE,1", "IASZERO,1", "CALIBRATION,1")
    ] + [
        ("unknown", t) for t in ("HELLO", "SCR,1", "LIGHT,50", "PANELSET", "ATTCOMP,0", "attrate,5", "NAV,,UP", "")
    ] + [("wrong serial", f"RESET,ALL,{serial[:-1]}{last}"), ("wrong serial", "RESET,ALL,")]


def wrong(b, r):
    """Nothing may be confirmed, said or changed."""
    before = b.calibration()
    b.wait_calm(2)
    b.pump(2)
    start = time.monotonic() - 2
    was = [b.error(start, f) for f in ("roll", "compass", "static")]
    lines = [(why, t, frame("RBCMD," + t)) for why, t in wrong_lines(b.hello[4])]
    good = frame("RBCMD,PANEL,5,0,0")
    lines += [("checksum", "PANEL,5,0,0", good[:-4] + (b"00" if good[-4:-2] != b"00" else b"01") + b"\r\n"),
              ("checksum", "PANEL,5,0,0", good[:-5] + b"\r\n"),  # none
              ("cut", "PANEL,5,0,0", good[:14] + b"\r\n"),
              ("cut", "PANEL,5,0,0", good[:-3] + b"\r\n"),  # one digit left of the checksum
              ("too long", "PANEL,5,0,0", good[:-5] + b"0" * 80 + b"\r\n"),
              ("not $RBCMD", "", frame("RBDSP,11,,1.0,,,,,1,1,,,,,,1,3BF0,,"))]
    start = time.monotonic()
    for _, _, raw in lines:
        b.write(raw)
        b.pump(0.06)  # one loop of the node
    b.pump(1)
    said = b.said(start)
    for why in dict.fromkeys(w for w, _, _ in lines):
        mine = [t for w, t, _ in lines if w == why]
        obeyed = [t for t in mine if any(m[2].startswith(echo("RBCMD," + t)[:-3]) for m in said)]
        r.check(f"dropped in silence, {why}", not obeyed, f"{len(mine)} lines" + (f", OBEYED: {obeyed}" if obeyed else ""))
    if not r.check("nothing said about them", not said, "; ".join(f"{c} {t}" for _, c, t in said)):
        b.touched.update(DEFAULTS, COMPASS, ("GPSCOMP", "ATTRATE"))  # what was changed is not known

    # A line cut by the next one, a line in two pieces: the good one is obeyed
    start = time.monotonic()
    ask = frame("RBCMD,CALIBRATION")
    b.write(good[:14] + ask)
    b.pump(0.6)
    b.write(ask[:9])
    b.pump(0.4)
    b.write(ask[9:])
    b.pump(0.6)
    said = [m[2] for m in b.said(start)]
    r.check("a line cut by the next one, and a line in two pieces: only the whole ones are obeyed",
            said.count(echo("RBCMD,CALIBRATION")) == 2 and not any("PANEL" in t for t in said))
    r.check("calibration and axes unchanged", b.calibration() == before)
    b.wait_calm(2)
    b.pump(2)
    start = time.monotonic() - 2
    now = [b.error(start, f) for f in ("roll", "compass", "static")]
    r.check("roll, heading and pressure unchanged", None not in was + now and abs(now[0] - was[0]) < 2 and
            abs(diff(now[1], was[1])) < 8 and abs(now[2] - was[2]) < 0.01,
            "moved by " + ", ".join("nothing seen" if None in p else f"{p[1] - p[0]:.3f}" for p in zip(was, now)))


def rate(b, r, ask, hz):
    says = f"rate {hz} Hz" if ask == hz else f"rate {hz} Hz; {ask} is not possible"
    r.command(f"ATTRATE,{ask}", says)
    start = time.monotonic()
    b.pump(3.2)
    at = [t for t, _ in b.since(start, "RBATT")]
    r.near(f"   measured after ATTRATE,{ask}", (len(at) - 1) / (at[-1] - at[0]) if len(at) > 1 else None, hz, 0.07 * hz, "Hz")


def heading_gone_and_back(b, r, command, says):
    r.command(command, says)
    start = time.monotonic()
    b.pump(0.6)
    r.check("   heading empty", b.empty(start, "compass") is True)


def cancel(b, r):
    r.command("MAGCAL,CANCEL", "calibration cancelled")
    start = time.monotonic()
    b.pump(0.6)
    r.check("   heading back", b.empty(start, "compass") is False)


def temperatures(b, r, found):
    """Half of the probes corrected, the others tell what they should read: all of one sentence, so at any power."""
    def half(probes):
        for p in probes:
            r.command(f"TCCAL,{p},1.1,5", f"{p} scale 1.1000 offset 5.00")
        b.pump(2.3)  # each is read once a second
        cyl, ems, oat = b.since(0, "RBCYL")[-1][1], b.since(0, "RBEMS")[-1][1], 15 - 0.00198 * truth(b.flight())[3]
        out = []
        for p in probes:
            shown = ems["oat"] if p == "OAT" else cyl[p.lower()]
            real = oat
            if p != "OAT":
                other = f"{p[:3]}{(int(p[3]) - 1 ^ 1) + 1}"  # 1 and 2, 3 and 4
                scale, offset = (float(x) for x in found["TCCAL," + other].split(","))
                more = {"EGT": 0.02, "CHT": 0.04}[p[:3]]  # from one cylinder to the next, over the outside air
                part = (1 + more * (int(p[3]) - 1)) / (1 + more * (int(other[3]) - 1))
                real = oat + ((cyl[other.lower()] or 0) - offset) / scale * part - oat * part
            want = real * 1.1 + 5
            out.append((p, shown, want, shown is not None and abs(shown - want) < 2.5 + 0.006 * abs(want)))
        for p in probes:
            b.command(f"TCCAL,{p},{found['TCCAL,' + p]}", wait=0)
        r.check("   temperatures corrected", all(o[3] for o in out),
                ", ".join(f"{p} {'none' if shown is None else f'{shown:.0f}'} for {want:.0f}" for p, shown, want, _ in out) + " C")
    half(("EGT1", "EGT3", "CHT1", "CHT3", "OAT"))
    half(("EGT2", "EGT4", "CHT2", "CHT4"))


def short(b, r, found):
    """At any time of the flight: everything is compared with the simulated flight at that moment."""
    mag, axis = b.calibration()
    r.check("CALIBRATION", bool(mag and axis), f"MAG {mag}, AXIS {axis}")
    wrong(b, r)

    # Roll, pressure and temperatures do not touch each other: at the same time
    b.pump(1.1)
    start = time.monotonic() - 2
    roll, static, compass = b.error(start, "roll"), b.error(start, "static"), b.error(start, "compass")

    r.command("PANEL,5,0,0")
    r.command("BAROADJ,300")
    temperatures(b, r, found)
    b.pump(1.5)
    start = time.monotonic() - 2
    panel = [float(x) for x in found["PANEL"].split(",")]
    moved = b.error(start, "roll")
    r.near("   roll moved by PANEL,5,0,0", None if None in (moved, roll) else abs(moved - roll), abs(5 - panel[0]), 1.5)
    now = b.error(start, "static")
    r.near("   static pressure moved by BAROADJ,300", None if None in (now, static) else now - static,
           (300 - int(found["BAROADJ"])) / 3386.39, 0.008, "inHg")
    turned = b.error(start, "compass")
    print(f"note: with PANEL,5,0,0 the heading moved by {diff(turned, compass):.1f} deg" if None not in (turned, compass)
          else "note: no heading with PANEL,5,0,0")
    r.command("PANEL," + found["PANEL"])
    r.command("BAROADJ," + found["BAROADJ"])
    for ask, hz in ((20, 20), (5, 5), (3, 2)):
        rate(b, r, ask, hz)
    start = time.monotonic() - 2
    now = b.error(start, "roll")
    r.near("   roll after PANEL is back", now, roll or 0, 1.5)
    r.command("ATTRATE,10", "rate 10 Hz")

    # Filters: the noise tells
    seen = {}
    for name, accel in (("none", 0), ("most", 25)):
        b.wait_calm(5.5)
        r.command(f"FILT,{accel},{accel},{accel}")
        r.command(f"MAGFILT,{min(accel, 20)}")
        start = time.monotonic() + 1.5
        b.pump(4.5)
        seen[name] = b.jitter(start, "roll"), b.jitter(start, "compass")
    for k, name in enumerate(("FILT", "MAGFILT")):
        no, most = seen["none"][k], seen["most"][k]
        r.check(f"   {name}: less noise with the strongest filter", None not in (no, most) and most < 0.5 * no,
                f"{no or 0:.3f} deg without, {most or 0:.3f} with")
    r.command("FILT," + found["FILT"])
    r.command("MAGFILT," + found["MAGFILT"])

    # Compass: read and write
    b.pump(1.5)
    b.wait_calm(1)
    b.pump(1)
    compass = b.error(time.monotonic() - 1, "compass")
    b.wait_calm(2.5)
    r.command("MAGOFS,40")
    b.pump(2)
    now = b.error(time.monotonic() - 1, "compass")
    shift = diff(40, float(axis.split(";")[7]))
    r.near("   heading moved by MAGOFS,40", None if None in (now, compass) else diff(now, compass), shift, 6)
    r.check("   and it is in CALIBRATION", b.calibration()[1].endswith(";40.00"))
    b.wait_calm(2.5)
    r.command("AXIS,CALIBRATION=" + axis, "AXIS CALIBRATION=" + axis)
    b.pump(2)
    now = b.error(time.monotonic() - 1, "compass")
    r.near("   heading after AXIS is written back", None if None in (now, compass) else diff(now, compass), 0, 6)
    r.command("AXIS,CALIBRATION=-1;2;3;2;1;-3;0.00;0.00", "AXIS refused")
    r.command("AXIS,CALIBRATION=1;2;3;2;2;-3;0.00;0.00", "AXIS refused")
    r.check("   axes unchanged", b.calibration()[1] == axis)
    def field():
        return [v for v in ([v[k] for k in ("mx", "my", "mz")] for _, v in b.since(0, "RBATT")[-1:]) if None not in v]
    upright = field()
    r.command("MAGMOUNT,1")  # upside down: the field turns over in any attitude
    r.check("   other axes in CALIBRATION", b.calibration()[1].split(";")[3:6] != axis.split(";")[3:6])
    b.pump(0.5)
    over = field()
    r.check("   the field of $RBATT turned over", bool(upright and over) and math.dist(upright[0], over[0]) > 30,
            " to ".join(";".join(f"{x:.0f}" for x in v[0]) if v else "nothing" for v in (upright, over)) + " uT")
    r.command("MAGMOUNT," + found["MAGMOUNT"])
    if b.calibration()[1] != axis:
        r.command("AXIS,CALIBRATION=" + axis, "AXIS CALIBRATION=" + axis)
    r.command("MAGVAR,3")
    r.command("MAGDIP,61")
    r.line("NOT SEEN", "MAGVAR and MAGDIP have no effect that the stream shows here; MAGVAR is used in --part circuit")
    r.command("MAGVAR," + found["MAGVAR"])
    r.command("MAGDIP," + found["MAGDIP"])

    # Calibrations: started and cancelled
    if truth(b.flight())[4] < 1:
        r.command("MAGCAL,START", "in-flight calibration refused")  # standing still there is no track
        start = time.monotonic()
        b.pump(0.6)
        r.check("   heading not touched", b.empty(start, "compass") is False)
    elif truth(b.flight())[4] > 15:
        heading_gone_and_back(b, r, "MAGCAL,START", "calibration; turn it banked")
        cancel(b, r)
    for command, says in (("MAGCAL,GROUND", "calibration; turn it banked"), ("MAGCAL,LEVEL", "level calibration")):
        heading_gone_and_back(b, r, command, says)
        r.command("MAGALIGN", "align refused")
        cancel(b, r)
    if mag.endswith(";0"):
        heading_gone_and_back(b, r, "MAGSWING,START", "swing; MARK")
        cancel(b, r)
    r.command("MAGSWING,MARK")  # with no swing: nothing to say
    r.command("MAGCAL,ACCEPT")
    r.check("   calibration unchanged", b.calibration() == (mag, axis))
    heading_gone_and_back(b, r, "MAGCAL,RESET", "calibration deleted")
    r.check("   none in CALIBRATION", b.calibration()[0] == "")
    r.command("MAGSWING,START", "swing refused")
    r.command("MAG,CALIBRATION=" + mag, "MAG CALIBRATION=" + mag)
    start = time.monotonic()
    b.pump(0.6)
    r.check("   heading back", b.empty(start, "compass") is False)

    # GPS: roll and pitch go, and come back after 10 s
    r.command("GPSCOMP,0")
    start = time.monotonic()
    b.pump(0.6)
    r.check("   roll and pitch empty, the rest sent", b.empty(start, "roll") is True and b.empty(start, "pitch") is True and
            b.empty(start, "ax") is False)
    r.command("GPSCOMP,1")
    b.write(frame("RBCMD,GPSBAUD," + found["GPSBAUD"]))  # in one breath: MAGCAL,START comes before the next fix
    b.touched.add("GPSBAUD")
    back = time.monotonic()
    r.command("MAGCAL,START", "in-flight calibration refused; no GPS fix")
    r.check("GPSBAUD," + found["GPSBAUD"], echo("RBCMD,GPSBAUD," + found["GPSBAUD"]) in [m[2] for m in b.said(back)], "confirmed")
    rate(b, r, 100, 20)
    rate(b, r, 4, 4)
    r.command("ATTRATE,10", "rate 10 Hz")
    b.pump(back + 14 - time.monotonic(), lambda: b.since(back, "RBATT")[-1][1]["roll"] is not None)
    filled = [t for t, v in b.since(back, "RBATT") if v["roll"] is not None]
    r.near("   roll and pitch back after GPSCOMP,1 and GPSBAUD", filled[0] - back if filled else None, 10.3, 1.2, "s")
    r.check("   GNSS sentences again", any(is_gnss(n) for t, n, _ in b.seen if t > back + 0.5))
    r.line("NOT SEEN", "IASZERO, CAGE and IASFILT: only in --part circuit")


def wait_for_start(b, before):
    """Before that second of a circuit; from the last standstill on if it has passed."""
    t = b.flight() % LAP
    if before < t < PARKED:
        print(f"waiting {PARKED - t:.0f} s for the next circuit", flush=True)
        b.wait_flight(b.flight() + PARKED - t)
    t = b.flight()
    lap = math.floor(t / LAP) + (1 if t % LAP >= PARKED else 0)
    return lap * LAP


def finished(b, r, zero, until, start, what, says):
    """A calibration that the flight completes: wait for its verdict."""
    b.pump(zero + until - b.flight(), lambda: any(says in m[2] for m in b.said(start)))
    text = [f"{m[2]}" for m in b.said(start) if m[1] == "MAG"]
    r.check(what, any(says in t for t in text), "; ".join(text))


def circuit(b, r, found):
    zero = wait_for_start(b, 16.5)
    b.wait_flight(zero + 11)
    mag, axis = b.calibration()

    # Swing: from a wrong mounting, north, east, south, west
    r.command("MAGMOUNT,5")
    swing = time.monotonic()
    r.command("MAGSWING,START", "swing; MARK")
    for k, t in enumerate((14, 30, 48, 66)):
        b.wait_flight(zero + t)
        start = time.monotonic()
        b.command("MAGSWING,MARK")
        b.pump(4, lambda: any("swing point" in m[2] for m in b.said(start)))
        r.check(f"MAGSWING,MARK {k + 1}", any("swing point taken" in m[2] for m in b.said(start)))
    b.pump(2)
    at = [t for t, _ in b.since(swing, "RBATT")]
    r.check("swing ended", any("swing OK" in m[2] for m in b.said(swing)),
            "; ".join(m[2] for m in b.said(swing) if m[1] == "MAG" and "point" not in m[2] and "MARK" not in m[2]) +
            f"; longest gap in $RBATT {max(y - x for x, y in zip(at, at[1:])):.2f} s")
    b.pump(2)
    r.near("   heading on west", b.error(time.monotonic() - 1.5, "compass"), 0, 5)
    now = b.calibration()[1].split(";")
    r.check("   the right axes were found", now[3:6] == axis.split(";")[3:6], ";".join(now))

    b.wait_flight(zero + 86)
    r.command("MAGALIGN", "align refused")  # parked
    # Taking off, the airspeed shows the lag of its filter
    b.wait_flight(zero + 139)
    lag = {}
    for level in (25, 0):
        r.command(f"IASFILT,{level}")
        b.pump(3.2)
        lag[level] = b.error(time.monotonic() - 1.2, "ias")
    r.check("   IASFILT: the airspeed is later with the strongest filter", None not in lag.values() and lag[25] < lag[0] - 2,
            ", ".join(f"{'none' if v is None else f'{v:.1f} km/h'} with {k}" for k, v in lag.items()))
    r.command("IASFILT," + found["IASFILT"])

    b.wait_flight(zero + 180)  # climbing straight
    pitch, compass = b.error(time.monotonic() - 4, "pitch"), b.error(time.monotonic() - 4, "compass")
    r.command("PANEL,0,5,0")
    b.pump(9)
    now = b.error(time.monotonic() - 3, "pitch")
    r.near("   pitch moved by PANEL,0,5,0", None if None in (now, pitch) else abs(now - pitch), 5, 1.5)
    r.command("PANEL,0,0,20")
    b.pump(9)
    moved = [b.error(time.monotonic() - 3, f) for f in ("roll", "pitch", "compass")]
    print("note: with PANEL,0,0,20 roll, pitch and heading are off by " +
          ", ".join("-" if v is None else f"{v:.1f}" for v in moved) + " deg")
    r.command("PANEL," + found["PANEL"])

    b.wait_flight(zero + 240)
    r.command("MAGALIGN", "align refused")  # in the turn
    b.wait_flight(zero + 290)
    start = time.monotonic()
    heading_gone_and_back(b, r, "MAGCAL,START", "calibration; turn it banked")
    finished(b, r, zero, 480, start, "MAGCAL,START completed by the two full turns", "calibration OK")
    b.wait_flight(zero + 484)
    r.near("   heading after it", b.error(time.monotonic() - 3, "compass"), 0, 6)
    r.check("   a new calibration", b.calibration()[0] not in ("", mag), b.calibration()[0])

    # Straight descent, at 180 degrees
    for variation in ("10", "0"):
        r.command("MAGVAR," + variation)
        r.command("MAGALIGN", "aligned to the GPS track")
        b.pump(4)
        off = b.error(time.monotonic() - 2, "compass")
        r.near(f"   heading against the track, variation {variation} east", off, -float(variation), 4)
    r.command("MAGVAR," + found["MAGVAR"])
    ias = b.error(time.monotonic() - 3, "ias")
    r.command("IASZERO")
    b.pump(4)
    now = b.error(time.monotonic() - 2, "ias")
    r.near("   airspeed unchanged by IASZERO in flight", None if None in (now, ias) else now - ias, 0, 3, "km/h")

    # Parked, 35 s
    b.wait_flight(zero + PARKED + 1)
    r.command("IASZERO")
    b.pump(2.5)
    v = b.values(time.monotonic() - 1.2, "RBAIR", "ias")
    r.check("   airspeed 0 after IASZERO", v != [] and set(v) == {0.0}, str(v))
    start = time.monotonic()
    b.command("CAGE")
    b.pump(8, lambda: any("gyro offset" in m[2] for m in b.said(start)))
    said = [m[2] for m in b.said(start)]
    r.check("CAGE", echo("RBCMD,CAGE") in said and any("gyro offset accepted" in t for t in said), "; ".join(said[1:]))
    turned = ";".join(["-1", "-2", "3"] + axis.split(";")[3:])
    for text, what in ((turned, "IMU half a turn round"), (axis, "IMU as before")):
        start = time.monotonic()
        r.command("AXIS,CALIBRATION=" + text, "AXIS CALIBRATION=" + text)
        b.pump(1)
        silent = time.monotonic()
        b.pump(14, lambda: b.since(silent, "RBATT"))
        at = b.since(silent, "RBATT")
        gap = at[0][0] - start if at else None
        r.check(f"   {what}: $RBATT stops for the gyro calibration, then comes back", gap is not None and gap > 4,
                "not back" if gap is None else f"silent for {gap:.1f} s")


def level(b, r, _found):
    zero = wait_for_start(b, 18.5)
    b.wait_flight(zero + 15)
    start = time.monotonic()
    heading_gone_and_back(b, r, "MAGCAL,LEVEL", "level calibration")
    finished(b, r, zero, 95, start, "MAGCAL,LEVEL, first step: the turn on the ground", "level turn; now tilt it")
    finished(b, r, zero, 300, start, "MAGCAL,LEVEL, second step: the first banks", "rocking OK")
    b.wait_flight(zero + 295)
    r.near("   heading after it", b.error(time.monotonic() - 3, "compass"), 0, 10)
    r.check("   marked as a level calibration", b.calibration()[0].endswith(";1"), b.calibration()[0])
    r.command("MAGSWING,START", "swing refused")
    start = time.monotonic()
    heading_gone_and_back(b, r, "MAGCAL,GROUND", "calibration; turn it banked")
    finished(b, r, zero, 480, start, "MAGCAL,GROUND completed by the two full turns", "calibration OK")
    b.wait_flight(zero + 484)
    r.near("   heading after it", b.error(time.monotonic() - 3, "compass"), 0, 6)
    r.check("   no longer a level calibration", b.calibration()[0].endswith(";0"), b.calibration()[0])


# ---- Leave it as found --------------------------------------------------------------------------------------------------


def restore(b, found, lines, cal):
    """Write back what was touched. A list of what could not be."""
    wrong_ones = []

    def put(text):
        for _ in range(3):
            if b.command(text)[0] == 1:
                return
        wrong_ones.append(text)
    touched = set(b.touched)
    if touched.intersection(COMPASS):
        put("MAGCAL,CANCEL")
    for name, value in found.items():
        if name in touched and name != "MAGMOUNT":
            put(f"{name},{value}")
    if "GPSCOMP" in touched:
        put("GPSCOMP,1")
    if "ATTRATE" in touched:
        put("ATTRATE,10")
    if touched.intersection(COMPASS):
        mag, axis = lines
        if mag:
            # With more digits than the node tells, when the copy has them. The line has room for 7 characters each
            put("MAG,CALIBRATION=" + (";".join(f"{x:.5f}"[:7] for x in cal[:6]) + f";{cal[6]}" if cal else mag))
        else:
            put("MAGCAL,RESET")
        if b.calibration()[1] != axis:
            put("MAGMOUNT," + found["MAGMOUNT"])
        if b.calibration()[1] != axis:  # stores the IMU axes too, so only if it must
            put("AXIS,CALIBRATION=" + axis)
        now = b.calibration()
        same = now[1] == axis and (now[0] == mag or (mag and now[0] and all(
            abs(float(x) - float(y)) < 0.0101 for x, y in zip(now[0].split(";"), mag.split(";")))))
        if not same:
            wrong_ones.append(f"CALIBRATION is {now}, was {lines}")
    return wrong_ones


def reset_all(b, r, found, lines):
    """Everything set to something else, then cleared. restore() writes it back."""
    for text in ("PANEL,5,0,0", "MAGOFS,40", "BAROADJ,300", "TCCAL,EGT1,1.2,50"):
        b.command(text)
    b.touched.update(DEFAULTS, COMPASS)
    r.command("RESET,ALL," + b.hello[4], copies=2)  # the sensor node and the engine node
    b.pump(1)
    mag, axis = b.calibration()
    r.check("   no calibration, default axes", mag == "" and axis == "1;2;3;2;1;-3;0.00;0.00", f"{mag!r}, {axis}")
    b.pump(9)
    start = time.monotonic() - 2
    r.check("   heading empty", b.empty(start, "compass") is True)
    v = b.values(start, "RBCYL", "egt1") + b.values(start, "RBCYL", "egt2")
    r.check("   temperatures not corrected", len(v) >= 2 and None not in v and abs(v[0] - v[-1]) < 40, str(v))
    r.near("   pressure not corrected", b.error(start, "static"), 0, 0.008, "inHg")
    b.pump(5, lambda: b.empty(time.monotonic() - 1, "roll") is False)
    r.near("   roll not corrected", b.error(time.monotonic() - 1, "roll"), 0, 2)


def run(b, args):
    b.pump(12, lambda: b.hello is not None)
    if b.hello is None:
        raise NotStarted("no $RBDSP in 12 s: not an RB-11 that knows it")
    pc = b.hello[4] == "000000000000" and b.hello[2] == "sim"  # rb11_sim leaves chip and image empty
    if b.hello[17] != IMAGE and not pc:
        raise NotStarted(f"the image is {b.hello[17] or 'unknown'}, not {IMAGE}: nothing was sent")
    # After a start roll and pitch come at about second 15; the long parts have to begin at once then
    b.pump(16 - b.flight(), lambda: b.values(0, "RBATT", "roll")[-1:] not in ([], [None]))
    b.pump(1.2 - (time.monotonic() - b.seen[0][0]))
    start = time.monotonic() - 1.2
    if not 10 <= len(b.since(start, "RBATT")) <= 14 or b.values(start, "RBATT", "roll")[-1] is None:
        raise NotStarted("not in its normal state: 10 $RBATT a second, with roll and pitch. Nothing was sent")
    found, cal = settings_in(args.settings) if args.settings else (dict(DEFAULTS), None)
    lines = b.calibration()
    b.touched.clear()
    if None in lines:
        raise NotStarted("no answer to CALIBRATION")
    if args.settings and cal and lines[0] != ";".join(f"{x:.2f}" for x in cal[:6]) + f";{cal[6]}":
        raise NotStarted("the calibration on the board is not the one in the copy: read a new copy")
    if not lines[0]:
        raise NotStarted("the compass is not calibrated: docs/simulator.md says how to get it back")
    print(f"found: version {b.hello[2]}, second {b.flight() % LAP:.0f} of the circuit\nto write it back by hand:")
    for text in [f"{k},{v}" for k, v in found.items()] + [f"{n},CALIBRATION={t}" for n, t in zip(("MAG", "AXIS"), lines)]:
        print(f"  {text}")
    r = Report(b)
    stopped = False
    try:
        {"short": short, "circuit": circuit, "level": level}[args.part](b, r, found)
        if args.reset:
            reset_all(b, r, found, lines)
    except KeyboardInterrupt:
        stopped = True
        print("stopped: writing the settings back", flush=True)
    finally:
        for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(s, signal.SIG_IGN)
        left = restore(b, found, lines, cal)
        print("settings written back and confirmed, calibration read again: the same" if not left else
              f"NOT RESTORED: {left}", flush=True)
    r.check("no line with a wrong checksum or format", b.bad == 0, str(b.bad))
    print(", ".join(f"{n} {k.lower()}" for k, n in r.counts.items()))
    return 1 if left or r.counts["FAIL"] else 130 if stopped else 0


def interrupt(_signal, _frame):
    raise KeyboardInterrupt


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--part", choices=("short", "circuit", "level"), default="short")
    ap.add_argument("--reset", action="store_true", help="at the end RESET,ALL with the right serial number")
    known = ap.add_mutually_exclusive_group(required=True)
    known.add_argument("--settings", metavar="COPY", help="copy of the settings area")
    known.add_argument("--assume-defaults", action="store_true", help="leave the firmware's defaults")
    args = ap.parse_args()
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):  # SIGINT too: a script may start us with it ignored
        signal.signal(s, interrupt)
    b = None
    try:
        b = Board(args.port)
        return run(b, args)
    except (NotStarted, OSError, ValueError, struct.error) as e:
        print(f"stopped: {e}", file=sys.stderr)
        return 2 if b is None or not b.touched else 1
    except KeyboardInterrupt:
        return 130
    finally:
        if b is not None:
            b.close()


if __name__ == "__main__":
    sys.exit(main())
