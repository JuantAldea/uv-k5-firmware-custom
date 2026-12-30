"""The programming cable, for the scripts beside this one.

Cable opens it and sends commands. Link also listens: the radio's text lines and its
replies to commands come down the same line, and it keeps them apart. The rest turns a
received AX.25 frame into something readable. Needs pyserial.
"""
import atexit
import collections
import errno
import os
import re
import struct
import sys
import time

OBFUSCATION = bytes.fromhex("166C14E62E910D402135D5401303E980")


def crc16(data, crc):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


class Cable:
    """Opens it, for this program alone, and sends commands."""
    def __init__(self, path):
        import serial
        self.port = serial.Serial()
        self.port.port, self.port.baudrate, self.port.timeout = path, 38400, 0.02
        self.port.dtr = self.port.rts = False           # some cables key a radio with these
        try:
            self.port.open()
        except serial.SerialException as e:
            if e.errno == errno.EBUSY:
                sys.exit(f"Another program is using {path}")
            sys.exit(f"Can't open {path}: {os.strerror(e.errno) if e.errno else e}")
        # Or another program could open it too, and get some of the replies
        self.lock("TIOCEXCL")
        atexit.register(self.close)
        self.port.reset_input_buffer()
        self.lost = 0                                   # commands sent again

    def lock(self, how):
        try:
            import fcntl
            import termios
        except ImportError:                             # Windows locks it anyway
            return
        fcntl.ioctl(self.port.fileno(), getattr(termios, how))

    def close(self):
        if self.port.is_open:
            self.lock("TIOCNXCL")
            self.port.close()

    def write(self, code, data):
        payload = struct.pack("<HH", code, len(data)) + data
        body = payload + struct.pack("<H", crc16(payload, 0))
        self.port.write(b"\xAB\xCD" + struct.pack("<H", len(payload))
                        + bytes(b ^ OBFUSCATION[i % 16] for i, b in enumerate(body)) + b"\xDC\xBA")


class Link(Cable):
    def __init__(self, path):
        super().__init__(path)
        self.rest = b""
        self.lines = collections.deque()                # text lines not yet taken, without their ends

    def pump(self):
        """Reads what is there, 20 ms at most. The replies, as (ID, data); lines go to self.lines."""
        self.rest += self.port.read(max(1, self.port.in_waiting))
        replies = []
        while True:
            start, end = self.rest.find(b"\xAB\xCD"), self.rest.find(b"\n")
            if start >= 0 and (end < 0 or start < end):
                body = self.rest[start + 4:]
                size = int.from_bytes(self.rest[start + 2:start + 4], "little")
                if len(self.rest) >= start + 4 and not 4 <= size <= 256:
                    self.rest = self.rest[:start] + self.rest[start + 2:]       # only looked like one
                    continue
                if len(self.rest) < start + 4 or len(body) < size + 4:
                    return replies
                if body[size + 2:size + 4] != b"\xDC\xBA":
                    self.rest = self.rest[:start] + self.rest[start + 2:]
                    continue
                plain = bytes(b ^ OBFUSCATION[i % 16] for i, b in enumerate(body[:size]))
                replies.append((int.from_bytes(plain[:2], "little"), plain[4:]))
                self.rest = self.rest[:start] + body[size + 4:]
            elif end >= 0:
                self.lines.append(self.rest[:end].rstrip(b"\r").decode("ascii", "backslashreplace"))
                self.rest = self.rest[end + 1:]
            else:
                return replies

    def request(self, code, data=b"", tries=3, wait=1.5):
        """The data of the reply, or None. tries=1 for what must not happen twice."""
        for _ in range(tries):
            self.write(code, data)
            end = time.monotonic() + wait
            while time.monotonic() < end:
                for kind, answer in self.pump():
                    if kind == code + 1:
                        return answer
        return None

    def listen(self, seconds=None):
        """The text lines as they come, for ever or for so long."""
        end = None if seconds is None else time.monotonic() + seconds
        while True:
            while self.lines:
                yield self.lines.popleft()
            if end is not None and time.monotonic() >= end:
                return
            self.pump()


# ------------------------------------------------------------------------- AX.25

def address(raw):
    call = bytes(b >> 1 for b in raw[:6]).decode("ascii", "replace").rstrip()
    ssid = raw[6] >> 1 & 15
    return f"{call}-{ssid}" if ssid else call


def parse_frame(raw):
    """A dict of what is in an AX.25 frame without its check bytes, or None if it is none."""
    addresses = []
    while len(addresses) < 10:
        a = raw[len(addresses) * 7:len(addresses) * 7 + 7]
        if len(a) < 7:
            return None
        addresses.append(a)
        if a[6] & 1:
            break
    rest = raw[len(addresses) * 7:]
    if len(addresses) < 2 or not addresses[-1][6] & 1 or len(rest) < 2:
        return None
    path = [address(a) + ("*" if a[6] & 0x80 else "") for a in addresses[2:]]
    info = rest[2:]
    p = {"from": address(addresses[1]), "to": address(addresses[0]), "path": path,
         "info": info.decode("ascii", "backslashreplace").rstrip("\r\n"), "hex": raw.hex().upper()}
    p["tnc2"] = f"{p['from']}>{','.join([p['to'], *path])}:{p['info']}"
    if rest[0] == 0x03 and rest[1] == 0xF0:             # an unnumbered frame without a protocol: APRS
        p.update(parse_info(info.rstrip(b"\r\n"), addresses[0]))
    else:
        p["type"] = "not APRS"
    return p


def parse_info(info, dest):
    if not info:
        return {"type": "empty"}
    kind, text = info[:1], info[1:]
    if kind in b"!=":
        return {"type": "position", **position(text)}
    if kind in b"/@":
        return {"type": "position", "time": text[:7].decode("ascii", "replace"), **position(text[7:])}
    if kind == b";" and len(text) >= 17:
        return {"type": "object", "name": text[:9].decode("ascii", "replace").rstrip(), "live": text[9:10] == b"*",
                "time": text[10:17].decode("ascii", "replace"), **position(text[17:])}
    if kind == b")" and (m := re.match(rb"([^!_]{3,9})([!_])", text)):
        return {"type": "item", "name": m[1].decode("ascii", "replace").rstrip(), "live": m[2] == b"!",
                **position(text[m.end():])}
    if kind == b":" and text[9:10] == b":":
        to, body = text[:9].decode("ascii", "replace").rstrip(), text[10:].decode("ascii", "backslashreplace")
        if m := re.fullmatch(r"(ack|rej)(\S{1,5})", body):
            return {"type": m[1], "addressee": to, "number": m[2]}
        body, brace, number = body.partition("{")
        return {"type": "message", "addressee": to, "text": body, **({"number": number} if brace else {})}
    if kind == b">":
        return {"type": "status", "text": text.decode("ascii", "backslashreplace")}
    if kind in b"`'\x1C\x1D":
        return {"type": "position", **mic_e(text, dest)}
    return {"type": "other"}


def position(text):
    """lat and lon in degrees, the symbol and the comment, or nothing if it is no position."""
    if m := re.match(rb"(\d\d)([\d ]{2})\.([\d ]{2})([NS])(.)(\d{3})([\d ]{2})\.([\d ]{2})([EW])(.)", text, re.S):
        def degrees(d, whole, hundredths):              # blanks: rounded on purpose
            return int(d) + float((whole + b"." + hundredths).replace(b" ", b"0")) / 60
        lat, lon = degrees(*m.group(1, 2, 3)), degrees(*m.group(6, 7, 8))
        p = {"lat": -lat if m[4] == b"S" else lat, "lon": -lon if m[9] == b"W" else lon,
             "symbol": (m[5] + m[10]).decode("ascii", "replace")}
        rest = text[m.end():]
    elif len(text) >= 13 and all(33 <= b <= 123 for b in text[1:9]) and not text[:1].isdigit():
        def base91(digits):
            n = 0
            for b in digits:
                n = n * 91 + b - 33
            return n
        p = {"lat": 90 - base91(text[1:5]) / 380926, "lon": base91(text[5:9]) / 190463 - 180,
             "symbol": text[:1].decode("ascii", "replace") + chr(text[9])}
        rest = text[13:]
    else:
        return {}
    return finish(p, rest)


def mic_e(text, dest):
    """Mic-E: the latitude is in the destination address."""
    digits, flags = "", []
    for c in (chr(b >> 1) for b in dest[:6]):
        if c.isdigit():
            digits, flag = digits + c, False
        elif "A" <= c <= "J" or "P" <= c <= "Y":
            digits, flag = digits + str(ord(c) - ord("A" if c <= "J" else "P")), True
        elif c in "KLZ":                                # a blank: rounded on purpose
            digits, flag = digits + "0", c != "L"
        else:
            return {}
        flags.append(flag)
    if len(text) < 8:
        return {}
    d, m, h = text[0] - 28 + 100 * flags[4], text[1] - 28, text[2] - 28
    d -= 80 if 180 <= d <= 189 else 190 if 190 <= d <= 199 else 0
    m -= 60 if m >= 60 else 0
    lat = int(digits[:2]) + int(digits[2:]) / 6000
    lon = d + (m + h / 100) / 60
    if min(d, m, h) < 0 or d > 179 or m > 59 or h > 99 or lat > 90:
        return {}
    speed, course = (text[3] - 28) * 10 + (text[4] - 28) // 10, (text[4] - 28) % 10 * 100 + text[5] - 28
    return finish({"lat": lat if flags[3] else -lat, "lon": -lon if flags[5] else lon,
                   "symbol": chr(text[7]) + chr(text[6]),
                   "speed_ms": round((speed - 800 if speed >= 800 else speed) * 0.514444, 1),
                   "course_deg": course - 400 if course >= 400 else course}, text[8:])


def finish(p, rest):
    p["lat"], p["lon"] = round(p["lat"], 5), round(p["lon"], 5)
    comment = rest.decode("ascii", "backslashreplace")
    if m := re.search(r"/A=(-?\d{5,6})", comment):
        p["alt_m"] = round(int(m[1]) * 0.3048, 1)
    p["comment"] = comment
    return p


def build_frame(tnc2):
    """An AX.25 frame without its check bytes from "FROM>TO,PATH:text"."""
    m = re.fullmatch(r"([^>:]+)>([^:]+):(.*)", tnc2, re.S)
    if not m:
        raise ValueError('write the packet as "FROM>TO,PATH:text"')
    to, *path = m[2].split(",")
    out = b""
    everyone = [to, m[1], *path]
    if len(everyone) > 10:
        raise ValueError("no more than 8 digipeaters")
    for i, name in enumerate(everyone):
        a = re.fullmatch(r"([A-Z0-9]{1,6})(?:-(1[0-5]|[0-9]))?", name.strip().upper())
        if not a:
            raise ValueError(f"{name.strip()!r} is no callsign: up to 6 letters and digits, and -0 to -15")
        last = i == len(everyone) - 1
        out += bytes(ord(c) << 1 for c in a[1].ljust(6)) + bytes([(0xE0 if i == 0 else 0x60) | int(a[2] or 0) << 1 | last])
    return out + b"\x03\xF0" + m[3].encode("ascii")


def pack_position(lat, lon):
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        raise ValueError("a latitude is -90 to 90, a longitude -180 to 180")
    return struct.pack("<ii", round(lat * 1e6), round(lon * 1e6))
