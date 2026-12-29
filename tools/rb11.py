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
"""Watch an RB-11 from a PC, or send it a command.

  tools/rb11.py PORT                     live values, the node's messages, rates and errors
  tools/rb11.py PORT --seconds 20        the same, then exit 1 if anything was wrong
  tools/rb11.py PORT --gnss              also print each sentence of the GPS receiver
  tools/rb11.py PORT --send MAGCAL,GROUND     send it, and print what the node says for a second
  tools/rb11.py PORT --send CALIBRATION       read the compass calibration and the axis mapping
"""
import argparse
import fcntl
import os
import select
import struct
import sys
import termios
import time
import tty

ATT = ("roll", "pitch", "yaw", "ax", "ay", "az", "gx", "gy", "gz", "gpsx", "gpsy", "gpsz",
       "mx", "my", "mz", "compass", "beta", "turn")
AIR = ("static", "qnh", "oat", "vs", "ias", "wind", "winddir")
CYL = ("cht1", "cht2", "cht3", "cht4", "egt1", "egt2", "egt3", "egt4")  # the EMS model
EMS = ("rpm", "map", "oilt", "oilp", "coolant", "oat", "fuelp", "fuel1", "fuel2", "volt")
FIELDS = {"RBATT": ATT, "RBAIR": AIR, "RBCYL": CYL, "RBEMS": EMS}
KEYS = ("UP", "DOWN", "PUSH", "A", "B", "C", "D")  # of $RBCMD,NAV
LEVELS = {"0": "info", "1": "WARNING", "2": "ERROR"}  # of $RBDIA
# RB-01 drops the source after the first two; the others are our own limit
MAX_GAP_S = {"RBATT": 1.0, "RBAIR": 2.0, "RBCYL": 3.0, "RBEMS": 3.0}


def checksum(text):
    cs = 0
    for c in text.encode("ascii"):
        cs ^= c
    return cs


def parse(line):
    """(name, {field: number or None}), or ValueError."""
    body, star, cs = line.partition("*")
    if not line.startswith("$") or not star or len(cs) != 2 or int(cs, 16) != checksum(body[1:]):
        raise ValueError(line)
    name, *values = body[1:].split(",")
    if is_gnss(name):
        return name, values
    if name == "RBDIA":
        if len(values) != 3 or values[0] not in LEVELS:
            raise ValueError(line)
        return name, values
    if name == "RBCMD":  # a knob node; the others send none
        if len(values) != 3 or values[0] != "NAV" or values[2] not in KEYS:
            raise ValueError(line)
        return name, values
    if name == "RBDSP":
        if len(values) < 18:  # fields are only added at the end
            raise ValueError(line)
        return name, values
    names = FIELDS[name] if name in FIELDS else ()
    if len(values) != len(names):
        raise ValueError(line)
    return name, {n: float(v) if v else None for n, v in zip(names, values)}


def is_gnss(name):
    return len(name) == 5 and (name[0] == "G" or name[:2] in ("BD", "QZ"))


def is_knob(hello):
    """hello: the values of $RBDSP without the uptime. A knob node obeys no command: groups 0."""
    return hello is not None and hello[14] == "0"


class Gnss:
    """The state of the receiver, from the sentences the node passes through."""

    QUALITY = {"0": "NO FIX", "1": "fix", "2": "DGPS fix", "4": "RTK fix", "5": "RTK float", "6": "DEAD RECKONING"}

    def __init__(self):
        self.last = None
        self.quality = self.used = self.hdop = self.mode = self.valid = ""
        self.view = {}  # (talker, signal): (satellites in view, {satellite: dB})

    def add(self, name, v, now):
        self.last = now
        kind = name[2:]
        if kind == "GGA" and len(v) >= 8:
            self.quality, self.used, self.hdop = v[5], v[6], v[7]
        elif kind == "RMC" and len(v) >= 2:
            self.valid = v[1]
        elif kind == "GSA" and len(v) >= 2:
            self.mode = {"1": "", "2": "2D ", "3": "3D "}.get(v[1], "")
        elif kind == "GSV" and len(v) >= 3:
            signal = v[-1] if len(v) % 4 == 0 else ""  # NMEA 4.10 and later add it
            key = name[:2], signal
            if v[1] == "1" or key not in self.view:
                self.view[key] = v[2], {}
            sats = v[3:-1] if signal else v[3:]
            for i in range(0, len(sats) - 3, 4):
                if sats[i + 3]:
                    self.view[key][1][sats[i]] = int(sats[i + 3])

    def text(self, now):
        if self.last is None:
            return "gnss -"
        if now - self.last > 3:
            return "gnss SILENT"
        if self.quality:
            fix = self.QUALITY.get(self.quality, "fix " + self.quality)
        else:
            fix = "fix" if self.valid == "A" else "NO FIX"
        if fix != "NO FIX":
            fix = self.mode + fix
        in_view = {}  # one system can be listed once for each signal
        for (talker, _), (count, _snr) in self.view.items():
            in_view[talker] = max(in_view.get(talker, 0), int(count or 0))
        snr = [s for _, sats in self.view.values() for s in sats.values()]
        return (f"gnss {fix}, used {self.used or '-'} of {sum(in_view.values())} in view, hdop {self.hdop or '-'}, "
                f"best {max(snr) if snr else '-'} dB")


def show(v):
    return "-" if v is None else f"{v:.2f}"


def ems_text(value, fresh):
    cyl = value["RBCYL"] if fresh["RBCYL"] else dict.fromkeys(CYL)
    oat = value["RBEMS"]["oat"] if fresh["RBEMS"] else None
    def group(names):
        return " ".join(f"{'-' if v is None else round(v):>4}" for v in (cyl[n] for n in names))
    return f"egt {group(CYL[4:])}  |  cht {group(CYL[:4])}  |  oat {'-' if oat is None else round(oat)} C"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--send", metavar="COMMAND", help="e.g. MAGCAL,GROUND: $RBCMD and the checksum are added")
    ap.add_argument("--gnss", action="store_true", help="print the GPS receiver's sentences")
    ap.add_argument("--seconds", type=float, help="stop after this long and judge")
    args = ap.parse_args()

    fd = os.open(args.port, os.O_RDWR | os.O_NOCTTY)
    tty.setraw(fd)
    try:  # DTR on, RTS off: the other way round resets the chip
        fcntl.ioctl(fd, termios.TIOCMBIS, struct.pack("I", termios.TIOCM_DTR))
        fcntl.ioctl(fd, termios.TIOCMBIC, struct.pack("I", termios.TIOCM_RTS))
    except OSError:
        pass  # a pseudo terminal has no modem lines
    if args.send:
        termios.tcflush(fd, termios.TCIFLUSH)
        body = "RBCMD," + args.send
        os.write(fd, f"${body}*{checksum(body):02X}\r\n".encode("ascii"))
        termios.tcdrain(fd)
        end, buf = time.monotonic() + 1, b""
        while time.monotonic() < end:
            if select.select([fd], [], [], 0.1)[0]:
                buf += os.read(fd, 4096)
        for raw in buf.split(b"\n")[:-1]:
            try:
                name, values = parse(raw.decode("ascii").rstrip("\r"))
            except ValueError:
                continue  # the first may be half a sentence
            if name == "RBDIA" and values[1] != "I2C":
                print(f"{LEVELS[values[0]]} {values[1]}: {values[2]}")
        return 0
    termios.tcflush(fd, termios.TCIFLUSH)

    start = time.monotonic()
    count, last, gap, value = {}, {}, {}, {}
    gnss = Gnss()
    hello = None
    keys = 0
    bad, buf, shown, first = 0, b"", start, True
    while args.seconds is None or time.monotonic() - start < args.seconds:
        if select.select([fd], [], [], 0.2)[0]:
            buf += os.read(fd, 4096)
        now = time.monotonic()
        *lines, buf = buf.split(b"\n")
        for raw in lines:
            if first:  # opened in the middle of a sentence
                first = False
                continue
            try:
                name, values = parse(raw.decode("ascii").rstrip("\r"))
                if is_gnss(name):
                    gnss.add(name, values, now)
            except ValueError:
                bad += 1
                print("bad:", raw)
                continue
            if is_gnss(name):
                if args.gnss or name[2:] == "TXT":  # TXT: antenna state, faults
                    print("  ", raw.decode("ascii").rstrip("\r"))
                continue
            if name == "RBDIA":
                print(f"   {LEVELS[values[0]]} {values[1]}: {values[2]}")
                continue
            if name == "RBCMD":
                keys += 1
                print(f"{now - start:6.1f}s  key {values[2]}")
                continue
            if name == "RBDSP":
                who = [v for i, v in enumerate(values) if i != 7]  # all but the uptime
                if who != hello:
                    hello = who
                    print(f"   hello: version {values[2] or '-'}, serial {values[4] or '-'}, reset reason {values[8] or '-'}, "
                          f"command groups {values[15] or '-'}, chip {values[16] or '-'}, image {values[17] or 'unknown'}")
                continue
            if name in last:
                gap[name] = max(gap.get(name, 0), now - last[name])
            count[name] = count.get(name, 0) + 1
            last[name], value[name] = now, values
        if now - shown < 1:
            continue
        shown = now
        if is_knob(hello):
            continue  # it sends keys only
        a, b = value.get("RBATT"), value.get("RBAIR")
        fresh = {n: n in last and now - last[n] < MAX_GAP_S[n] for n in FIELDS}
        if "RBCYL" in last or "RBEMS" in last:
            print(f"{now - start:6.0f}s  {ems_text(value, fresh)}  |  bad {bad}")
            if "RBATT" not in last and "RBAIR" not in last:
                continue  # the flight simulator sends both
        text = f"{now - start:6.0f}s  "
        text += "attitude SILENT" if not fresh["RBATT"] else (
            f"roll {show(a['roll'])} pitch {show(a['pitch'])} g {show(a['ax'])} turn {show(a['turn'])}"
            f" compass {show(a['compass'])}")
        text += "  |  " + ("air SILENT" if not fresh["RBAIR"] else
                           f"static {b['static']:.3f} inHg vs {show(b['vs'])} ft/min")
        print(text + f"  |  {gnss.text(now)}  |  bad {bad}")
    ok = bad == 0
    if is_knob(hello):
        print(f"keys: {keys}, bad lines: {bad}")
        return 0 if ok else 1
    model = [n for n in FIELDS if n in count] or ("RBATT", "RBAIR")
    if "RBCYL" not in count and "RBEMS" not in count:
        model = ("RBATT", "RBAIR")  # a sensor node: the missing one is BAD
    for n in model:
        c, g = count.get(n, 0), gap.get(n, 0)
        good = c > 1 and g < MAX_GAP_S[n]
        ok = ok and good
        print(f"${n}: {c} sentences, {c / args.seconds:.1f} Hz, longest gap {g:.2f} s {'ok' if good else 'BAD'}")
    print(f"bad lines: {bad}")
    return 0 if ok else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
