#!/usr/bin/env python3
"""Tries APRS, RS41, the relay and the PC's commands without a radio.

    test_radio.py                     every image below
    test_radio.py relay sender        only these
    test_radio.py --keep              and leaves what each scene printed in build/

Builds the firmware's own sources for the PC (radio/radio.c), with the switches of each
image, and lets the real tools in utils/ talk to it. What the pretended radio transmits
is decoded here from its tones and its modem's bytes, not with the firmware's code.
Takes about a minute. Needs gcc, make, arm-none-eabi-gcc (make asks for it) and pyserial.

It says nothing about the radio signal itself: that takes a radio (docs/APRS.md,
docs/RS41.md).
"""
import argparse
import json
import os
import re
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
UTILS = os.path.join(ROOT, "utils")
BUILD = os.path.join(HERE, "build")
FRAMES = os.path.join(HERE, "recordings", "rs41-test-frames.txt")
sys.path.insert(0, UTILS)
sys.dont_write_bytecode = True
from k5link import build_frame, parse_frame  # noqa: E402

IMAGES = {"normal": [],
          "relay": ["ENABLE_RS41=1"],
          "relaytest": ["ENABLE_RS41=1", "ENABLE_RS41_RELAY_TEST=1"],
          "sender": ["ENABLE_RS41_TX=1"],
          "rs41": ["ENABLE_APRS=0", "ENABLE_RS41_RX=1", "ENABLE_RS41_TX=1"],
          "aprstest": ["ENABLE_APRS_TX_TEST=1"]}
MENU, EXIT, PTT = 10, 13, 99
OWN = "N0TEST>APOVK5,WIDE1-1,WIDE2-1"                # as radio.c sets it up


# ------------------------------------------------------------------------- building

def make(*args):
    return subprocess.run(["make", "-C", ROOT, *args], capture_output=True, text=True).stdout


def build(name, switches):
    """The image `name` for this PC, with the options and files that make would use"""
    flags = re.search(r"(-D(ENABLE|APRS|RS41|ALERT|SQL)_\S+ ?)+", make("-n", "-B", *switches))
    objects = re.findall(r"^OBJS :?= (.*)$", make("-pn", *switches, "features"), re.M)
    if not flags or not objects:
        raise RuntimeError(f"{name}: make doesn't take {' '.join(switches)}")
    flags = flags[0].replace("-DENABLE_UART_RC ", "")
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)

    def adapted(source, *changes):
        with open(os.path.join(ROOT, source)) as f:
            text = f.read()
        for old, new in changes:
            text, n = re.subn(old, new, text, flags=re.M)
            if not n:
                raise RuntimeError(f"{source} has changed: no {old}")
        path = os.path.join(out, os.path.basename(source))
        with open(path, "w") as f:
            f.write(text)
        return path

    sources = [os.path.join(HERE, "radio", "radio.c"), os.path.join(HERE, "radio", "aprs.c"),
               adapted("app/uart.c", (r"NVIC_SystemReset\(\);", "__builtin_abort();"), (r'^ *#include "ARMCM0.h"', "")),
               # radio.c has its own of these two
               adapted("driver/bk4819.c", (r"^uint16_t BK4819_ReadRegister\(", "uint16_t Real_ReadRegister("),
                       (r"^void BK4819_WriteRegister\(", "void Real_WriteRegister("))]
    sources += [os.path.join(ROOT, s + ".c") for s in ("app/radiosonde", "app/rs41", "app/rs41_serial", "app/rs41_log", "app/aprs_tx_test")
                if f"{s}.o" in objects[-1].split()]
    sources += [os.path.join(ROOT, s + ".c") for s in ("radio", "functions", "frequencies", "misc", "dcs", "driver/gpio", "helper/battery",
                                                       "external/printf/printf")]
    cmsis = "external/CMSIS_5/"
    options = ["-g", "-w", "-std=gnu2x", "-fshort-enums", "-DPRINTF_INCLUDE_CONFIG_H", "-DSONDE_BATTERY_S=4",
               *("-I" + os.path.join(ROOT, d) for d in ("", "app", "driver", cmsis + "CMSIS/Core/Include",
                                                        cmsis + "Device/ARM/ARMCM0/Include"))]
    if "ENABLE_APRS_TX " in flags + " ":
        tones = os.path.join(out, "tones.o")
        subprocess.run(["gcc", *options, "-DAPRS_TONES_HOST_TEST", "-c", "-o", tones, os.path.join(ROOT, "app/aprs_tones.c")], check=True)
        sources.append(tones)
    program = os.path.join(out, "radio")
    # The parts of the radio that nothing here reaches are left out, so their symbols are missing.
    # 32-bit addresses (-no-pie), as the firmware has them
    subprocess.run(["sh", "-c", f'exec gcc "$@" {flags}', "sh", *options, "-ffunction-sections", "-no-pie", "-o", program, *sources,
                    "-Wl,--gc-sections", "-Wl,--unresolved-symbols=ignore-all"], check=True)
    return program


# ------------------------------------------------------------------- what it transmits

def checksum(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = crc >> 1 ^ 0x8408 if crc & 1 else crc >> 1
    return crc ^ 0xFFFF


def decode_tones(changes, end):
    """The packets in a list of (seconds, REG_71): read in the middle of each bit, 1200 a second"""
    start, levels, k = changes[1][0], [1], 1
    while (at := start + (len(levels) - 0.5) / 1200) < end:
        while k + 1 < len(changes) and changes[k + 1][0] <= at:
            k += 1
        levels.append(0 if changes[k][1] > 12389 else 1)            # above 1200 Hz, so 2200
    packets, bits, ones, inside = [], [], 0, False
    for before, level in zip(levels, levels[1:]):
        if before == level:                                         # no change of tone is a 1
            ones += 1
            bits.append(1)
            continue
        if ones == 6:                                               # a flag, 01111110
            data = bits[:-7]
            if inside and len(data) >= 17 * 8 and len(data) % 8 == 0:
                packets.append(bytes(sum(b << n for n, b in enumerate(data[i:i + 8])) for i in range(0, len(data), 8)))
            bits, inside = [], True
        elif ones != 5:                                             # after five it is only stuffing
            bits.append(0)
        ones = 0
    return packets


class Sent:
    """One transmission: APRS has .packets, RS41 has .frame"""

    def __init__(self, line):
        kind, mhz, power, amplifier, *rest = line.split()
        self.mhz, self.power, self.amplifier = float(mhz), int(power), amplifier == "1"
        self.packets, self.frame = [], None
        if kind == "RS41":
            self.frame = rest[0]
            return
        changes = [(float(at), int(tone)) for at, tone in (c.split(":") for c in rest[1:])]
        for raw in decode_tones(changes, float(rest[0])):
            good = checksum(raw[:-2]) == int.from_bytes(raw[-2:], "little")
            self.packets.append(parse_frame(raw[:-2])["tnc2"] if good else "damaged")


# -------------------------------------------------------------------------- the scenes

class Radio:
    """A pretended radio that is on, for a `with`"""

    def __init__(self, image, scene, *options, seconds=60):
        self.port = os.path.join(BUILD, f"cable-{scene}")
        if os.path.lexists(self.port):
            os.unlink(self.port)
        self.log = os.path.join(BUILD, f"{scene}.txt")
        with open(self.log, "w") as out:
            self.process = subprocess.Popen([os.path.join(BUILD, image, "radio"), self.port, f"seconds={seconds}", *options],
                                            stdout=out, stderr=subprocess.STDOUT)

    def __enter__(self):
        while not os.path.lexists(self.port):
            if self.process.poll() is not None:
                raise RuntimeError(f"the pretended radio stopped: {self.text()}")
            time.sleep(0.05)
        self.started = time.monotonic()
        time.sleep(0.2)
        return self

    def wait_until(self, seconds):
        """That long since it was switched on, the clock of key="""
        time.sleep(max(0, self.started + seconds - time.monotonic()))

    def __exit__(self, *error):
        self.process.kill()
        self.process.wait()
        os.unlink(self.port)

    def text(self):
        with open(self.log) as f:
            return f.read()

    def sent(self):
        lines = self.text().split("\n")[:-1]                        # the last may not be finished
        return [Sent(line) for line in lines if line.startswith(("APRS ", "RS41 "))]

    def silent(self):
        """It hasn't transmitted at all, not even a bare carrier"""
        return "KEYED" not in self.text()

    def measured(self):
        """What the radio did each time that it measured its battery, since the RS41 screen opened"""
        return re.findall(r"^MEASURED \S+ (.*)$", self.text().partition("OPENED")[2], re.M)

    def amplifier(self):
        """The seconds that the power amplifier was on, each time"""
        return [float(s) for s in re.findall(r"^AMPLIFIER (\S+)$", self.text(), re.M)]

    def packets(self):
        return [p for s in self.sent() for p in s.packets]

    def tool(self, name, *args):
        r = subprocess.run([sys.executable, "-B", os.path.join(UTILS, name), self.port, *map(str, args)],
                           capture_output=True, text=True, timeout=60)
        return r.stdout + r.stderr

    def frames(self, seconds, *args):
        """The RS41 frames that the radio receives in so long"""
        lines = self.tool("rs41_log.py", "--json", "--seconds", seconds, *args).splitlines()
        return [r for r in map(json.loads, (line for line in lines if line.startswith("{"))) if r["event"] == "frame"]


results, printing = [], threading.Lock()


def check(what, good, found=""):
    with printing:
        results.append(bool(good))
        print(f"{'ok    ' if good else 'FAILED'}  {what}" + ("" if good else f"\n        {str(found)[:600]}"), flush=True)


def hold(key, start, seconds):
    return f"key={key}@{start}-{start + seconds}"


def items(packets):
    return [p for p in packets if ":)TEST0001!4500." in p]


def relay():
    """Receives RS41, passes it on as APRS once PTT was pressed, and does what the PC asks meanwhile"""
    with Radio("relay", "relay", f"fly={FRAMES}", hold(PTT, 6, 1.2)) as r:
        frames = r.frames(5, "--open", "--freq", 402.5)
        good = [f for f in frames if f["id"] == "TEST0001" and abs(f.get("lat", 0) - 45) < 0.01 and abs(f.get("lon", 0) + 93) < 0.01]
        check("relay: RS41 frames come in, with ID and position", len(good) >= 3 and len(good) == len(frames), frames)
        check("relay: nothing is transmitted before PTT", r.silent())
        r.frames(7)
        check("relay: PTT turns it on, and it sends the sonde as an APRS item", len(items(r.packets())) == 1, r.packets())
        check("relay: on the main screen's frequency", all(s.mhz == 144.9 and s.amplifier for s in r.sent()), [s.mhz for s in r.sent()])
        check("relay: goes on receiving after that", len(r.frames(3)) >= 1)
        r.tool("aprs_pc.py", "beacon")
        time.sleep(2)
        check("relay: sends a beacon from the RS41 screen", any(p.startswith(OWN + ":!4500.00N/09300.00W") for p in r.packets()), r.packets())
        check("relay: and goes on receiving", len(r.frames(3)) >= 1)
        said = r.tool("rs41_log.py", "--close")
        check("relay: the PC closes the RS41 screen", "closed" in said and "CLOSED 144.9000" in r.text(), said)


def relaytest():
    """The relay's bench test: receives a frame, waits 8 s, and sends"""
    with Radio("relaytest", "relaytest", f"fly={FRAMES}", hold(PTT, 4, 1.2)) as r:
        r.frames(5, "--open")
        check("relay test: waits", r.silent(), r.packets())
        r.frames(9)
        check("relay test: then sends the item, without a path", any(p.startswith("N0TEST>APOVK5:)TEST0001!") for p in r.packets()), r.packets())


def normal():
    """The standard image: APRS both ways"""
    heard = ["N0TEST-7>APRS,WIDE1-1:!4545.67N/09315.00W>Hello /A=001234", "N0CALL-9>APZK5::N0TEST   :hi there{12",
             "N0CALL>APRS:;SONDE01  *120000z4545.67N/09315.00WO tiny", "N0CALL>APRS:=/5L!!<*e7>7P[ packed",
             "N0CALL-5>S32U6T,WIDE1-1,WIDE2-1:`(_f\"Oj/]mic", "N0CALL>APRS:)TEST0001!4500.00N/09300.00WO/A=003281"]
    path = os.path.join(BUILD, "heard.txt")
    with open(path, "w") as f:
        f.writelines(build_frame(p).hex() + "\n" for p in heard)
    with Radio("normal", "normal", f"heard={path}") as r:
        said = r.tool("aprs_pc.py", "listen", "on")
        check("normal: the PC turns listening on", "on" in said, said)
        lines = [json.loads(line) for line in r.tool("aprs_pc.py", "monitor", "--json", "--seconds", 5).splitlines()]
        check("normal: six kinds of received packet reach the PC, unchanged", [p["tnc2"] for p in lines] == heard, lines)
        check("normal: five of them have a position", sum("lat" in p for p in lines) == 5, lines)
        for args, expected in ((["beacon"], OWN + ":!4500.00N/09300.00W"), (["position", 45.5, -93.25], OWN + ":!4530.00N/09315.00W"),
                               (["msg", "N0CALL-7", "hello there"], OWN + "::N0CALL-7 :hello there"),
                               (["raw", "N0TEST-7>APZK5:>raw"], "N0TEST-7>APZK5:>raw")):
            said = r.tool("aprs_pc.py", *args)
            time.sleep(2)
            check(f"normal: the PC sends: {args[0]}", r.packets()[-1:] and r.packets()[-1].startswith(expected), [said, r.packets()])
        said = r.tool("aprs_pc.py", "status")
        check("normal: status", "144.9000 MHz" in said and "6 packets" in said, said)
        said = r.tool("rs41_send.py", "--hex", FRAMES)
        check("normal: an RS41 command gets a clear answer", "doesn't answer" in said, said)


def refusals():
    """What must not be transmitted isn't, and the PC is told"""
    def refused(option, tool, *args, says):
        with Radio("sender", f"no-{option}", option) as r:
            said = r.tool(tool, *args)
            time.sleep(1)
            check(f"refuses to send: {option}, {tool}", re.search(says, said) and r.silent(), said)

    with ThreadPoolExecutor() as pool:
        for job in [pool.submit(refused, "nocall", "aprs_pc.py", "beacon", says="didn't send"),
                    pool.submit(refused, "lock", "rs41_send.py", "--hex", FRAMES, says="refused"),
                    pool.submit(refused, "menu", "rs41_send.py", "--hex", FRAMES, says="busy")]:
            job.result()


def sends_what_it_gets(r, image):
    with open(FRAMES) as f:
        frames = f.read().split()
    short = os.path.join(BUILD, f"three-{image}.txt")
    with open(short, "w") as f:
        f.write("\n".join(frames[:3]) + "\n")
    said = r.tool("rs41_send.py", "--freq", 402.5, "--hex", short)
    got = [s for s in r.sent() if s.frame]
    check(f"{image}: RS41 frames from the PC go out byte for byte", [s.frame for s in got] == frames[:3], said)
    # Level 1 of 3 does without the amplifier
    check(f"{image}: on 402.5 MHz, at the lowest power", all(s.mhz == 402.5 and s.power == 0 and not s.amplifier for s in got),
          [(s.mhz, s.power, s.amplifier) for s in got])
    check(f"{image}: nor is the amplifier on for a moment before or after", got and not r.amplifier(), r.amplifier())


def sender():
    """APRS, and only sending RS41"""
    with Radio("sender", "sender", hold(PTT, 12, 3)) as r:
        sends_what_it_gets(r, "sender")
        before = len(r.sent())
        r.wait_until(17)
        own = [s for s in r.sent()[before:] if s.frame]
        check("sender: PTT sends its own flight", 2 <= len(own) <= 4, len(own))
        r.tool("aprs_pc.py", "beacon")
        time.sleep(2)
        check("sender: and a beacon", any(p.startswith(OWN + ":!") for p in r.packets()), r.packets())


def rs41():
    """RS41 both ways: PTT sends only on the send page"""
    with Radio("rs41", "rs41", f"fly={FRAMES}", hold(PTT, 4, 1.5), hold(MENU, 7, 1.2), hold(PTT, 10, 3), hold(MENU, 15, 1.2)) as r:
        frames = r.frames(6, "--open", "--freq", 402.5)
        check("rs41: frames come in", len(frames) >= 3, frames)
        check("rs41: PTT transmits nothing on the receiving page", r.silent())
        r.frames(8)
        own = [s for s in r.sent() if s.frame]
        check("rs41: PTT sends on the send page", 2 <= len(own) <= 4, len(own))
        check("rs41: receives again after leaving it", len(r.frames(6)) >= 2)
        before = len(r.sent())
        r.tool("rs41_send.py", "--id", "TEST0001", "--lat", 45, "--lon", -93, "--alt", 1000, "--count", 3)
        check("rs41: the PC sends from the RS41 screen", len(r.sent()) == before + 3, len(r.sent()) - before)
        check("rs41: and it receives after that", len(r.frames(4)) >= 1)


def rs41_powers():
    """Only level 3 uses the amplifier, and the others don't even while the radio starts to send"""
    with Radio("rs41", "powers") as r:
        said = r.tool("rs41_send.py", "--freq", 402.5, "--power-sweep")
        time.sleep(1)
        got = [s.amplifier for s in r.sent()]
        check("power: RS41 at 1 and 2 without the amplifier, at 3 with it", got == [False] * 10 + [True] * 5, [got, said])
        check("power: it is on just once, for level 3", len(on := r.amplifier()) == 1 and on[0] > 4, on)


def aprs_powers():
    """The same on the APRS test screen, where 3 to 7 use it"""
    with Radio("aprstest", "aprs-powers") as r:
        said = r.tool("aprs_test.py", "--count", 1, "--power", "1,2,3,5")
        got = [(s.amplifier, s.power > 0) for s in r.sent()]
        check("power: APRS at 1 and 2 without the amplifier, at 3 and 5 with it",
              got == [(False, False), (False, False), (True, False), (True, True)] and len(r.packets()) == 4, [got, said])
        check("power: it is on just twice, for 3 and 5", len(on := r.amplifier()) == 2 and min(on) > 0.3, on)


def fresh_battery():
    """The RS41 screen opened with the radio on its cradle, which makes the battery read too high, and taken off"""
    with Radio("rs41", "cradle", "battery=8.94@0", "battery=8.2@6") as r:
        r.tool("rs41_log.py", "--open", "--seconds", 1, "--json")
        said = r.tool("rs41_send.py", "--id", "TEST0001", "--count", 2)
        check("battery: too high on the cradle, so it refuses", "BATTERY TOO HIGH: 8.9" in said and r.silent(), said)
        r.wait_until(7)
        said = r.tool("rs41_send.py", "--id", "TEST0001", "--count", 2)
        check("battery: sends once it is off the cradle", len(r.sent()) == 2, said)


def fresh_battery_relay():
    """The same for the relay"""
    with Radio("relay", "relay-cradle", f"fly={FRAMES}", "battery=8.94@0", "battery=8.2@5", hold(PTT, 6, 1.2)) as r:
        r.frames(10, "--open", "--freq", 402.5)
        check("battery: the relay sends once it is off the cradle", len(items(r.packets())) == 1, r.packets())


def fresh_battery_aprs():
    """The same on the APRS test screen"""
    with Radio("aprstest", "aprs-cradle", "battery=8.94@0", "battery=8.2@6") as r:
        said = r.tool("aprs_test.py", "--count", 1)
        check("battery: the APRS test refuses on the cradle", "BATTERY" in said and r.silent(), said)
        r.wait_until(7)
        said = r.tool("aprs_test.py", "--count", 1)
        check("battery: and sends once it is off", len(r.packets()) == 1, said)


def flat_battery():
    """It runs low while sending. A short dip doesn't count."""
    with Radio("rs41", "flat", "battery=6.1@5", "battery=7.8@6.5", "battery=6.1@10") as r:
        said = r.tool("rs41_send.py", "--id", "TEST0001", "--count", 20)
        time.sleep(3)
        check("battery: sending stops when it is low, not for a dip", 8 <= len(r.sent()) <= 14, [len(r.sent()), said])
        check("battery: the PC is told", re.search(r"BATTERY TOO LOW: 6\.(09|10) V", said), said)


def low_battery():
    """It runs low while receiving, for hours perhaps: the screen says so, and no frame suffers"""
    with Radio("rs41", "low", f"fly={FRAMES}", "battery=6.5@6") as r:
        frames = r.frames(24, "--open", "--freq", 402.5)
        check("battery: measured now and then while receiving, but not during a frame", set(r.measured()) == {"idle"} and len(r.measured()) >= 8, r.measured())
        check("battery: the screen warns when it is low", "LCD" in r.text() and " LOWBAT" in r.text())
        numbers = [f["number"] for f in frames]
        check("battery: no frame is lost by that", len(numbers) >= 20 and numbers == list(range(numbers[0], numbers[0] + len(numbers))), numbers)


SCENES = [("rs41", rs41_powers), ("aprstest", aprs_powers), ("rs41", low_battery), ("rs41", fresh_battery), ("rs41", flat_battery), ("relay", fresh_battery_relay), ("aprstest", fresh_battery_aprs),
          ("relay", relay), ("relaytest", relaytest), ("normal", normal), ("sender", refusals), ("sender", sender), ("rs41", rs41)]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("images", nargs="*", metavar="IMAGE", help=", ".join(IMAGES))
    parser.add_argument("--keep", action="store_true", help="leave build/ there")
    args = parser.parse_args()
    if unknown := set(args.images) - set(IMAGES):
        parser.error(f"no image {', '.join(sorted(unknown))}: {', '.join(IMAGES)}")
    wanted = args.images or list(IMAGES)

    os.makedirs(BUILD, exist_ok=True)
    with ThreadPoolExecutor() as pool:
        for job in [pool.submit(build, name, IMAGES[name]) for name in wanted]:
            job.result()
        for job in [pool.submit(scene) for image, scene in SCENES if image in wanted]:
            job.result()
    print(f"{sum(results)} of {len(results)} good" + (f", see {BUILD}" if args.keep else ""))
    if not args.keep and all(results):
        subprocess.run(["rm", "-r", BUILD], check=True)
    sys.exit(not all(results))


if __name__ == "__main__":
    main()
