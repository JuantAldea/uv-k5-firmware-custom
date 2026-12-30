#!/usr/bin/env python3
"""Record what several serial ports say, each line with the PC's time.

    record.py k5=/dev/ttyUSB1:38400 ttgo=/dev/ttyACM0:115200

writes k5-DATE.log and ttgo-DATE.log until Ctrl-C, or for --seconds. This is how a
UV-K5 (ENABLE_RS41_RX_PC=1) and an rdzTTGOSonde were recorded side by side, for
compare.py. Only listens, leaves DTR and RTS low, and finds a port again if it goes
away.

A TTGO also prints the name of its Wi-Fi network and its addresses. --sondes-only
keeps only the lines with a decoded sonde, which is all that compare.py reads: use it
for anything to be shared. Needs pyserial.
"""
import argparse
import re
import threading
import time

import serial

COLOURS = re.compile(r"\x1b\[[0-9;]*m")
SONDE = re.compile(r"RS41 (idx=\d+ id=|\d+ [A-Z]+)")      # the TTGO's, the UV-K5's


def record(name, path, baud, args, stop):
    file = time.strftime(f"{name}-%Y%m%d-%H%M%S.log")
    with open(file, "w", encoding="latin1") as out:
        def say(line):
            line = COLOURS.sub("", line).rstrip()
            if not args.sondes_only or SONDE.search(line):
                out.write(time.strftime("%H:%M:%S") + f".{int(time.time() % 1 * 1000):03d} {line}\n")
                out.flush()

        print(f"{path} to {file}", flush=True)
        while not stop.is_set():
            port = serial.Serial()
            port.port, port.baudrate, port.timeout = path, baud, 0.2
            port.dtr = port.rts = False
            rest = b""
            try:
                port.open()
                while not stop.is_set():
                    rest += port.read(max(1, port.in_waiting))
                    *lines, rest = rest.split(b"\n")
                    for line in lines:
                        say(line.decode("latin1"))
            except (OSError, serial.SerialException) as e:
                print(f"{path}: {e}. Trying again", flush=True)
                stop.wait(1)
            finally:
                port.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("ports", nargs="+", metavar="NAME=PORT:BAUD")
    parser.add_argument("--seconds", type=float)
    parser.add_argument("--sondes-only", action="store_true", help="only the lines with a decoded sonde")
    args = parser.parse_args()

    stop, threads = threading.Event(), []
    for p in args.ports:
        m = re.fullmatch(r"([\w-]+)=(.+):(\d+)", p)
        if not m:
            parser.error(f"{p}: write NAME=PORT:BAUD")
        threads.append(threading.Thread(target=record, args=(m[1], m[2], int(m[3]), args, stop)))
    for t in threads:
        t.start()
    try:
        stop.wait(args.seconds)
    except KeyboardInterrupt:
        print()
    stop.set()
    for t in threads:
        t.join()


if __name__ == "__main__":
    main()
