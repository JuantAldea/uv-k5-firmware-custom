#!/usr/bin/env python3
"""How many of the RS41 frames that a TTGO decoded does our decoder get?

    compare.py                          the recordings of 2026-12-29, beside this file
    compare.py K5.log TTGO.log          two of your own, from record.py

Runs the UV-K5's recorded captures through app/rs41.c as it is now, with and without
the Reed-Solomon repair, so a change to the decoder shows without a radio. A frame that
neither receiver got isn't in it.

The groups are the UV-K5's frequency, or the setting in the modem test's recordings,
and the last two letters of the ID: in these recordings DC, DN and DW, the ways the
RT-950 PRO started its frames. "Complete" is the ID and a position in the same frame;
"wrong" is anything that differs from the TTGO's. Needs a C compiler.
"""
import collections
import os
import re
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
RECORDED = [("rs41-modem-capture3-2026-12-29.log", "rs41-ttgo-2026-12-29.log"),
            ("rs41-modem-capture4-2026-12-29.log", "rs41-ttgo-2026-12-29.log"),
            ("rs41-modem-capture5-2026-12-29.log", "rs41-ttgo-2026-12-29.log"),
            ("rs41-sonde-capture1-2026-12-29.log", "rs41-ttgo-2026-12-29.log"),
            ("rs41-sonde-capture2-2026-12-29.log", "rs41-ttgo2-2026-12-29.log"),
            ("rs41-sonde-capture3-2026-12-29.log", "rs41-ttgo3-2026-12-29.log")]
STATUS, POSITION = 1, 8                                 # RS41_CRC_STATUS, RS41_CRC_GPS3

Frame = collections.namedtuple("Frame", "time id number lat lon alt")
Capture = collections.namedtuple("Capture", "time group plain repaired")


def seconds(line):
    return int(line[:2]) * 3600 + int(line[3:5]) * 60 + float(line[6:12])


def ttgo_frames(path):
    for line in open(path, encoding="latin1"):
        if m := re.search(r"RS41 idx=\d+ id=(\w+) frame=(\d+) lat=([-\d.]+) lon=([-\d.]+) alt=(-?\d+)", line):
            yield Frame(seconds(line), m[1], int(m[2]), float(m[3]), float(m[4]), int(m[5]))


def captures(path, decoders):
    results = []
    for decoder in decoders:
        with open(path, "rb") as log:
            out = subprocess.run([decoder], stdin=log, capture_output=True, check=True, text=True).stdout
        results.append([line.split() for line in out.splitlines()])
    when, group = None, "?"
    each = zip(*results)
    for line in open(path, encoding="latin1"):
        if m := re.search(r" CAP (?:cfg=(\d+)|freq=(\d+))", line):
            when = seconds(line)
            group = f"setting {int(m[1]):2}" if m[1] else f"{int(m[2]) / 1e6:.4f} MHz"
        elif " HEX " in line:
            plain, repaired = next(each)
            yield Capture(when if when is not None else seconds(line), group, plain, repaired)


def differs(result, frame):
    """Whether what was decoded is another ID or position than the TTGO's"""
    good, _, name, number, lat, lon, alt = result
    good = int(good)
    if good & STATUS and (name, int(number)) != (frame.id, frame.number):
        return True
    return bool(good & STATUS and good & POSITION and (
        abs(int(lat) / 1e6 - frame.lat) > 0.0003 or abs(int(lon) / 1e6 - frame.lon) > 0.0003
        or abs(int(alt) / 100 - frame.alt) > 2))


def compare(k5, ttgo, decoders, totals):
    caps = list(captures(k5, decoders))
    if not caps:
        sys.exit(f"{k5} has no captures: record it with an ENABLE_RS41_RX_PC=1 image")
    groups = collections.defaultdict(lambda: [0] * 5)
    for f in ttgo_frames(ttgo):
        if not caps[0].time - 1.2 <= f.time <= caps[-1].time + 1:
            continue
        # The UV-K5 decodes a frame within about a second of the TTGO
        near = [c for c in caps if -0.35 < c.time - f.time < 1.2]
        before = [c for c in caps if c.time <= f.time + 1.2] or caps
        group = groups[(near or before)[-1].group, f.id[-2:]]
        group[0] += 1
        if near:
            c = max(near, key=lambda c: bin(int(c.repaired[0])).count("1"))
            both = STATUS | POSITION
            for i, yes in enumerate((int(c.plain[0]) > 0, int(c.plain[0]) & both == both,
                                     int(c.repaired[0]) & both == both, differs(c.plain, f) or differs(c.repaired, f)), 1):
                group[i] += yes
    print(f"\n{os.path.basename(k5)}")
    for (group, kind), row in sorted(groups.items()):
        show(f"{group}  {kind}", row)
        for i, n in enumerate(row):
            totals[i] += n


def show(name, row):
    print(f"  {name:22}{row[0]:6}{row[1]:14}{row[2]:10}{row[3]:13}{row[4]:7}")


def main():
    if len(sys.argv) not in (1, 3) or "-h" in sys.argv or "--help" in sys.argv:
        sys.exit(__doc__)
    pairs = [tuple(sys.argv[1:])] if len(sys.argv) == 3 else [
        tuple(os.path.join(HERE, "recordings", name) for name in pair) for pair in RECORDED]
    totals = [0] * 5
    with tempfile.TemporaryDirectory() as build:
        decoders = []
        for name, flags in (("plain", []), ("repaired", ["-DENABLE_RS41_REPAIR"])):
            decoders.append(os.path.join(build, name))
            subprocess.run(["cc", "-O2", "-I" + ROOT, *flags, "-o", decoders[-1], os.path.join(HERE, "replay.c"),
                            os.path.join(ROOT, "app/rs41.c"), "-lm"], check=True)
        print(f"{'':24}{'sent':>6}{'any block':>14}{'complete':>10}{'with repair':>13}{'wrong':>7}", end="")
        for k5, ttgo in pairs:
            compare(k5, ttgo, decoders, totals)
    print()
    show("all", totals)
    if totals[0]:
        print(f"  complete: {100 * totals[2] / totals[0]:.0f}%, with repair {100 * totals[3] / totals[0]:.0f}%")


if __name__ == "__main__":
    main()
