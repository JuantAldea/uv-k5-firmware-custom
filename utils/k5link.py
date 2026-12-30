"""The programming cable, for the scripts beside this one.

Needs pyserial.
"""
import atexit
import errno
import os
import struct
import sys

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
