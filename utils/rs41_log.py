#!/usr/bin/env python3
"""Show and save the serial log of a build with ENABLE_RS41_LOG=1.

    python3 utils/rs41_log.py /dev/ttyUSB0 [log file]

Only listens. Ctrl-C to stop. Needs pyserial.
"""
import sys
import time

import serial


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    path = sys.argv[2] if len(sys.argv) > 2 else time.strftime("rs41-log-%Y%m%d-%H%M%S.txt")

    port = serial.Serial()
    port.port, port.baudrate, port.timeout = sys.argv[1], 38400, 0.5
    port.dtr = port.rts = False  # some cables key a radio with these
    port.open()
    print(f"Listening on {port.port}, saving to {path}", flush=True)

    rest = b""
    with open(path, "a", encoding="ascii") as out:
        while True:
            rest += port.read(max(1, port.in_waiting))
            *lines, rest = rest.split(b"\n")
            for line in lines:
                text = line.decode("ascii", "backslashreplace").rstrip("\r")
                out.write(f"{time.strftime('%H:%M:%S')} {text}\n")
                out.flush()
                print(text if len(text) <= 160 else text[:157] + "...", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
