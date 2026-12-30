#!/usr/bin/env python3
"""Make a UV-K5 with an ENABLE_RS41_TX=1 build send RS41 frames with your data.

    rs41_send.py /dev/ttyUSB0 --id TEST0001 --lat 45 --lon -93 --alt 1000 --speed 12 --course 60 --climb 5
    rs41_send.py /dev/ttyUSB0 --csv flight.csv          a row per frame; - for standard input
    rs41_send.py /dev/ttyUSB0 --hex frames.txt          whole frames, 640 hex digits a line
    rs41_send.py /dev/ttyUSB0 --own-flight              the radio's own pretended flight

It opens the Sonde screen (F + 9) itself if the radio is on its main screen, and
sends on the frequency shown there; --freq 402.5 sets it from here, in MHz, and it
stays set. The radio transmits at once, a frame a second, and stops at the end, on
Ctrl-C, on EXIT on the radio, or 3 s after it last heard from here. With --ptt it
only sends while PTT is held on the radio, on the screen's send page (MENU).

A CSV starts with a line of column names, any of: id, number, lat, lon, alt, speed,
course, climb, sats, battery, week, tow, ground, damage, power. What a row leaves out stays as it
was, from the options at first; number and time count on, and the position moves
on by speed, course and climb. Units:
degrees, m, m/s, V; tow is the second of the GPS week. The sensors send zeros.

The power goes from 1 to 3, all for a receiver on the same table: one there without
an antenna got -86, -78 and -46 dBm. --power-sweep sends five frames at each; the
hundreds of the frame number are the power.

Transmit only where you are authorized to. Needs pyserial.
"""
import argparse
import csv
import math
import random
import re
import struct
import sys
import time

from k5link import OBFUSCATION, Cable, crc16

HEADER = bytes([0x10, 0xB6, 0xCA, 0x11, 0x22, 0x96, 0x12, 0xF8])
MASK = bytes.fromhex(
    "96833E51B14908983205590EF944C6262160C2EA795D6DA15469470CDCE85CF1"
    "F776827F0799A22C937C3063F5102E61D0BCB4B606AAF423786E3BAEBF7B4CC1")
GENERATOR = bytes.fromhex("7590D97FF7ED01CE2B3D488249E5967366D8EDB246A9767A")
FRAME = 320
A, E2 = 6378137.0, 0.00669437999014                     # WGS84
SWEEP = (1, 2, 3)
PING = 0x0722, b"\x02\xFF"                             # changes nothing
CLOSED, OK, BUSY, STOPPED, ORDER, RANGE = range(6)             # app/rs41_serial.h
FIELDS = ("number", "lat", "lon", "alt", "speed", "course", "climb", "sats", "battery", "week", "tow", "ground", "damage", "power")


def gf_mul(a, b):
    p = 0
    while b:
        if b & 1:
            p ^= a
        a = (a << 1) ^ (0x11D if a & 0x80 else 0)
        b >>= 1
    return p


def check_bytes(plain):
    """Reed-Solomon (255,231), two interleaved codewords: bytes 8 to 55."""
    out = b""
    for k in range(2):
        r = bytearray(24)
        for i in range(FRAME - 2 + k, 55, -2):
            f = plain[i] ^ r[23]
            r = bytearray([gf_mul(f, GENERATOR[0])]) + bytearray(r[j - 1] ^ gf_mul(f, GENERATOR[j]) for j in range(1, 24))
        out += r
    return out


def earth_fixed(d):
    """Position (cm) and speed (cm/s) as the sonde sends them."""
    lat, lon, course = (math.radians(d[k]) for k in ("lat", "lon", "course"))
    n = A / math.sqrt(1 - E2 * math.sin(lat) ** 2)
    pos = ((n + d["alt"]) * math.cos(lat) * math.cos(lon), (n + d["alt"]) * math.cos(lat) * math.sin(lon),
           (n * (1 - E2) + d["alt"]) * math.sin(lat))
    east, north, up = d["speed"] * math.sin(course), d["speed"] * math.cos(course), d["climb"]
    out = up * math.cos(lat) - north * math.sin(lat)
    vel = (out * math.cos(lon) - east * math.sin(lon), out * math.sin(lon) + east * math.cos(lon),
           north * math.cos(lat) + up * math.sin(lat))
    return [round(100 * x) for x in pos], [round(100 * x) for x in vel]


def build(d):
    """A frame as it goes on air: scrambled, each byte lowest bit first."""
    def block(kind, data):
        return bytes([kind, len(data)]) + data + struct.pack("<H", crc16(data, 0xFFFF))

    status = bytearray(40)
    struct.pack_into("<H8sB", status, 0, int(d["number"]) & 0xFFFF, d["id"].encode("ascii"), round(d["battery"] * 10))
    status[13] = 0 if d["ground"] else 1
    status[16] = 21                                     # inside temperature
    status[22] = 50                                     # the calibration's last piece; this is piece 0, always
    pos, vel = earth_fixed(d)
    week_ms = round(d["tow"] * 1000)
    plain = bytearray(HEADER + bytes(48) + b"\x0F"
                      + block(0x79, bytes(status)) + block(0x7A, bytes(42))
                      + block(0x7C, struct.pack("<HI", int(d["week"]), week_ms) + bytes(24)) + block(0x7D, bytes(89))
                      + block(0x7B, struct.pack("<3i3hBBB", *pos, *vel, int(d["sats"]), 3, 15)) + block(0x76, bytes(17)))
    assert len(plain) == FRAME
    plain[8:56] = check_bytes(plain)
    for i in random.sample(range(8, FRAME), int(d["damage"])):
        plain[i] ^= random.randrange(1, 256)
    return bytes(plain[:8]) + bytes(b ^ MASK[i % 64] for i, b in enumerate(plain) if i >= 8)


def rows(args):
    """What each frame says."""
    now = time.time() - 315964800 + 18                  # GPS time: 18 leap seconds ahead
    d = {k: float(getattr(args, k)) for k in FIELDS if getattr(args, k) is not None}
    d.setdefault("week", now // 604800)
    d.setdefault("tow", float(int(now % 604800)))
    d["id"] = args.id
    source = None
    if args.csv:
        file = sys.stdin if args.csv == "-" else open(args.csv, newline="")
        source = csv.DictReader(iter(file.readline, ""), skipinitialspace=True)
        unknown = set(source.fieldnames or ()) - set(FIELDS) - {"id"}
        if unknown:
            sys.exit(f"Unknown columns: {', '.join(sorted(unknown))}")
    sent = 0
    while source or args.power_sweep or not args.count or sent < args.count:
        if source:
            row = next(source, None)
            if row is None:
                return
            d.update({k: v if k == "id" else float(v) for k, v in row.items() if k and v not in (None, "")})
        if args.power_sweep:
            if sent == 5 * len(SWEEP):
                return
            d["power"] = SWEEP[sent // 5]
            d["number"] = d["power"] * 100 + sent % 5
        yield dict(d)
        sent += 1
        lat, course = math.radians(d["lat"]), math.radians(d["course"])
        w = math.sqrt(1 - E2 * math.sin(lat) ** 2)
        d["lat"] += math.degrees(d["speed"] * math.cos(course) / (A * (1 - E2) / w ** 3 + d["alt"]))
        d["lon"] += math.degrees(d["speed"] * math.sin(course) / ((A / w + d["alt"]) * max(math.cos(lat), 1e-6)))
        d["lon"] = (d["lon"] + 180) % 360 - 180
        d["alt"] += d["climb"]
        d["number"] += 1
        d["tow"] += 1
        if d["tow"] >= 604800:
            d["tow"], d["week"] = d["tow"] - 604800, d["week"] + 1


def check(d, real_id):
    if not re.fullmatch(r"[A-Z0-9]{8}", d["id"]):
        sys.exit(f"The ID {d['id']!r} should be 8 letters and digits")
    if re.fullmatch(r"[A-Z][0-9]{7}", d["id"]) and not real_id:
        sys.exit(f"{d['id']} looks like a real sonde's ID: a receiver could put it on a public map. --real-id sends it anyway")
    for k, low, high in (("lat", -90, 90), ("lon", -180, 180), ("alt", -1000, 100000), ("sats", 0, 255), ("battery", 0, 25.5),
                         ("speed", 0, 300), ("climb", -300, 300), ("week", 0, 65535), ("tow", 0, 604800), ("damage", 0, FRAME - 8), ("power", 1, 3)):
        if k in d and not low <= d[k] <= high:
            sys.exit(f"{k} is {d[k]:g}, not between {low} and {high}")


def frames(args):
    """(the frame, its power if given, what to call it)"""
    if args.hex:
        for n, line in enumerate(open(args.hex), 1):
            if line.strip():
                frame = bytes.fromhex(line)
                if len(frame) != FRAME:
                    sys.exit(f"{args.hex} line {n}: {len(frame)} bytes, not {FRAME}")
                if frame[:8] != HEADER:
                    sys.exit(f"{args.hex} line {n}: it should start with {HEADER.hex().upper()}, and the rest be scrambled as on air")
                yield frame, args.power, f"line {n}"
        return
    for d in rows(args):
        check(d, args.real_id)
        yield build(d), d.get("power"), f"{d['id']} #{d['number']:.0f}  {d['lat']:.5f} {d['lon']:.5f} {d['alt']:.0f} m"


refused = ""                                            # why the radio did, from its log


class Radio(Cable):
    def __init__(self, path):
        super().__init__(path)
        self.heard = b""                                # the last of what came, for its text
        self.dead = False

    def command(self, code, data):
        """(result, whether a frame still waits)"""
        r = self.ask(code, data)
        if r is None:
            sys.exit("The radio doesn't answer. Is it on, with an ENABLE_RS41_TX=1 image, and the cable in?")
        return r[4], bool(r[5])

    def ask(self, code, data):
        """The whole reply, or None.

        The radio may be slow: it hears nothing while a frame goes out, or for 3 s
        after it refused to transmit, and only 256 bytes wait for it meanwhile. So
        what follows a silence is a short PING. The radio answers in order: a reply to
        that alone means the command or its reply was lost, and only then is it sent
        again.
        """
        global refused
        for self.again in range(3):
            self.write(code, data)
            got, pings, end = b"", 0, time.monotonic() + 1
            while True:
                new = self.port.read(max(1, self.port.in_waiting))
                got += new
                # The log's text comes down the same line, and may be cut by the end of a command
                self.heard = (self.heard + new)[-500:]
                if m := re.search(rb"REFUSED ([^\r\n]*)\r", self.heard):
                    refused = m[1].decode("ascii", "replace")
                mine, others = [], 0
                for m in re.finditer(rb"\xAB\xCD([\x08\x0C])\x00", got):
                    r = bytes(b ^ OBFUSCATION[i] for i, b in enumerate(got[m.end():m.end() + m[1][0]]))
                    if len(r) == m[1][0]:
                        kind = struct.unpack_from("<H", r)[0]
                        if kind == code + 1:
                            mine.append(r)
                        elif kind == PING[0] + 1:
                            others += 1
                late = time.monotonic() >= end
                if code == PING[0]:                     # their replies look the same
                    if len(mine) == 1 + pings:
                        return mine[0]
                    lost = bool(mine)
                else:
                    if mine and (others == pings or late):
                        return mine[0]
                    lost = others > 0
                if late:
                    if lost:
                        break
                    if pings == (0 if self.dead else 3):
                        self.dead = True
                        return None
                    self.write(*PING)
                    pings += 1
                    end = time.monotonic() + 1
            self.lost += 1
        return None

    def open_screen(self):
        """Opens the Sonde screen. Nothing happens if it is open, or the image is too old for this."""
        for _ in range(20):
            r = self.ask(0x0726, bytes([1, 0, 0, 0]))
            if r is None or r[5]:
                return
            if r[4] == BUSY:
                sys.exit("The radio is busy: leave its menu or scan first, so that it shows its main screen")
            time.sleep(0.1)

    def ptt(self, on, power=None):
        """on: 0, 1, or 2 = only set the power"""
        return self.command(0x0722, bytes([on, 0xFF if power is None else int(power)]))

    def tune(self, mhz):
        """Sets the frequency and gives back the one the radio says it is on."""
        r = self.ask(0x0724, struct.pack("<I", round(mhz * 100000)))
        if r is None and self.dead:
            sys.exit("The radio doesn't answer. Is it still on?")
        if r is None:
            sys.exit("This radio's image can't set the frequency from here: flash a newer one, or set it on the radio")
        complain(r[4])
        if r[4] == BUSY:
            sys.exit("The radio is transmitting: release PTT on it first")
        is_on = struct.unpack_from("<I", r, 8)[0] / 100000
        if r[4] != OK or abs(is_on - mhz) > 0.00001:
            sys.exit(f"The radio didn't take {mhz:g} MHz: it is on {is_on:.4f} MHz")
        return is_on

    def give(self, frame):
        """Hands over a frame, once the one before has gone."""
        for half in range(2):
            start = time.monotonic()
            while True:
                result, _ = self.command(0x0720, bytes([half, 0]) + frame[half * 160:half * 160 + 160])
                # Sent again although it had arrived: the frame waits, or has gone. (After
                # 3 s without a word the radio forgets the first half, which looks the same.)
                if half == 1 and self.again and result in (BUSY, ORDER) and time.monotonic() - start < 2.5:
                    break
                complain(result)
                if result != BUSY:
                    break
                time.sleep(0.02)


def complain(result):
    if result == CLOSED:
        sys.exit("Open the Sonde screen on the radio first: F + 9")
    if result == STOPPED:
        sys.exit(f"The radio refused to transmit: {refused}" if refused else "Stopped: EXIT was pressed on the radio")
    if result == ORDER:
        sys.exit("The radio lost half a frame. Try again")


def send(args):
    radio = Radio(args.port)
    if radio.ptt(0)[0] == CLOSED:
        radio.open_screen()
    complain(radio.ptt(0)[0])                       # nothing left over from before
    if args.freq is not None:
        print(f"The radio is on {radio.tune(args.freq):.4f} MHz", flush=True)
    sent = 0
    try:
        if args.own_flight:
            print("Sending the radio's own flight. Ctrl-C to stop", flush=True)
            end = time.monotonic() + args.count + 0.5 if args.count else math.inf
            while time.monotonic() < end:
                complain(radio.ptt(1, args.power)[0])
                time.sleep(0.5)
            return
        if args.ptt:
            print("Hold PTT on the radio to send", flush=True)
        for frame, power, name in frames(args):
            radio.give(frame)
            complain(radio.ptt(2 if args.ptt else 1, power)[0])
            sent += 1
            print(f"{sent:5}  {name}" + (f"  power {power:.0f}" if power is not None else ""), flush=True)
        while sent:                                     # the last one goes out
            result, waiting = radio.ptt(1) if not args.ptt else radio.command(0x0720, bytes([1, 0]) + bytes(160))
            if result != ORDER:                         # what that half gets when none waits
                complain(result)
            if not waiting:
                break
            time.sleep(0.05)
    except KeyboardInterrupt:
        print()
    finally:
        if radio.lost:
            print(f"{radio.lost} commands or replies were lost on the cable, and sent again", flush=True)
        radio.ptt(0)
        radio.close()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("port", help="the serial port, or - to print the frames in hex and send nothing")
    what = p.add_mutually_exclusive_group()
    what.add_argument("--csv")
    what.add_argument("--hex")
    what.add_argument("--own-flight", action="store_true")
    what.add_argument("--power-sweep", action="store_true", help="five frames at each power")
    p.add_argument("--count", type=int, default=30, help="frames to send; 0: until Ctrl-C (default 30; not for --csv and --hex)")
    p.add_argument("--ptt", action="store_true", help="wait for PTT on the radio instead of keying it")
    p.add_argument("--freq", type=float, metavar="MHZ", help="400 to 406 (default: what the radio's Sonde screen is on)")
    p.add_argument("--id", default="TEST00K5")
    p.add_argument("--real-id", action="store_true", help="allow an ID like a real sonde's")
    for name, default in (("number", 1), ("lat", 45), ("lon", -93), ("alt", 1000), ("speed", 12), ("course", 60), ("climb", 5),
                          ("sats", 9), ("battery", 3.0), ("week", None), ("tow", None), ("damage", 0), ("power", 1)):
        p.add_argument("--" + name, type=float, default=default,
                       help={"damage": "bytes to spoil at random, to test error correction", "week": "GPS week (default: now)",
                             "tow": "GPS second of the week (default: now)", "power": "1 to 3 (default 1, the least that was received)"}.get(name, "default %(default)s"))
    p.add_argument("--ground", action="store_true", help="say it is not in flight")
    args = p.parse_args()
    if args.freq is not None and not 400 <= args.freq <= 406:
        p.error(f"--freq is in MHz, 400 to 406, not {args.freq:g}")
    if args.freq is not None and args.port == "-":
        p.error("--freq needs a radio")
    if args.port == "-":
        for frame, _, _ in frames(args):
            print(frame.hex().upper())
    else:
        send(args)


if __name__ == "__main__":
    main()
