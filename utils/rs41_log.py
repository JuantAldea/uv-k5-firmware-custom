#!/usr/bin/env python3
"""RS41 radiosondes on a PC, received by a UV-K5 with ENABLE_RS41_RX_PC=1.

    rs41_log.py /dev/ttyUSB0 [log file]             show the radio's log, and save it
    rs41_log.py /dev/ttyUSB0 --json                 a JSON object a line, for another program
    rs41_log.py /dev/ttyUSB0 --open --freq 402.5    open the RS41 screen and tune first
    rs41_log.py /dev/ttyUSB0 --close                back to the main screen, and stop

Never transmits. The radio only receives RS41 on that screen, F + 9; --open does the
same from the main screen. With --json nothing is saved unless you name a file, which
gets the radio's own text either way.

The objects have an "event":
    frame    a decoded sonde. id, position and so on are only there if that part of
             this very frame arrived intact, except the id: "id_from" says "frame", or
             "before" if it is the last one heard. Degrees, m, m/s.
    capture  what the radio caught, decoded or not, with the bytes in "hex"
    status   once a second: frequency, signal and counts
    screen   from this program: whether the RS41 screen is open, and its frequency
Needs pyserial.
"""
import argparse
import json
import struct
import sys
import time

from k5link import Link
from rs41_send import BUSY, CLOSED, OK

ASK, OPEN, CLOSE = 0, 1, 2
CRC_STATUS, CRC_GPS1, CRC_GPS3 = 0x01, 0x04, 0x08       # app/rs41.h
NEEDS = "Is it on, and is its image built with ENABLE_RS41_RX_PC=1?"


def fields(words):
    """key=value words as a dict, or None if one was damaged on the cable"""
    out = {}
    for word in words:
        key, equals, value = word.partition("=")
        if not equals:
            return None
        out[key] = value
    return out


class Parser:
    """The radio's lines in, dicts out. A frame and a capture are two lines each."""
    def __init__(self):
        self.capture = self.frame = None

    def feed(self, line):
        words = line.split()
        try:
            # The power-on lines, or half a line, are nobody's business
            if len(words) < 4 or words[0] != "RS41":
                return None
            ms, event = int(words[1]), words[2]
            return self.event(ms, event, words[3:])
        except (KeyError, ValueError, TypeError):       # damaged on the cable
            return None

    def event(self, ms, event, words):
        if event == "HEX":
            capture, self.capture = self.capture, None
            return capture and {**capture, "hex": bytes.fromhex(words[0]).hex().upper()}
        f = fields(words)
        if event == "CAP":
            self.capture = {"event": "capture", "radio_ms": ms, "freq_mhz": int(f["freq"]) / 1e6, "bytes": int(f["bytes"]),
                            "decoded": f["taken"] == "1"}
        elif event == "FRAME":
            good = int(f["crc"], 16)
            self.frame = {"event": "frame", "radio_ms": ms, "id": f["id"], "id_from": "frame" if good & CRC_STATUS else "before"}
            if good & CRC_STATUS:
                self.frame.update(number=int(f["nr"]), battery_v=int(f["batt_mv"]) / 1000)
            if good & CRC_GPS1:
                self.frame.update(gps_week=int(f["week"]), gps_tow_s=int(f["tow_ms"]) / 1000)
            self.good = good
        elif event == "POS":
            frame, self.frame = self.frame, None
            if frame and self.good & CRC_GPS3:
                frame.update(lat=int(f["lat_1e6"]) / 1e6, lon=int(f["lon_1e6"]) / 1e6, alt_m=int(f["alt_cm"]) / 100,
                             speed_ms=int(f["vh_cm"]) / 100, climb_ms=int(f["vv_cm"]) / 100,
                             course_deg=int(f["hdg_10"]) / 10, sats=int(f["sats"]))
            return frame
        elif event == "STAT":
            return {"event": "status", "radio_ms": ms, "freq_mhz": int(f["freq"]) / 1e6, "rssi_dbm": int(f["rssi"]),
                    "syncs": int(f["syncs"]), "frames": int(f["rx"]), "frames_ok": int(f["ok"]), "positions": int(f["pos"])}
        return None


def screen(link, action):
    """Whether the screen is open. Opening or closing it takes the radio a moment."""
    for _ in range(20):
        answer = link.request(0x0726, bytes([action, 0, 0, 0]))
        if answer is None:
            sys.exit(f"The radio doesn't answer. {NEEDS}")
        is_open = bool(answer[1])
        if action == ASK or is_open == (action == OPEN):
            return is_open
        if answer[0] == BUSY:
            sys.exit("The radio is busy: leave its menu or scan first, so that it shows its main screen")
        time.sleep(0.1)
    sys.exit(f"The radio didn't {'open' if action == OPEN else 'close'} the RS41 screen")


def tune(link, mhz):
    """Sets the frequency, or only asks for it with 0. The one the radio is on, in MHz."""
    answer = link.request(0x0724, struct.pack("<I", round(mhz * 100000)))
    if answer is None:
        sys.exit(f"The radio doesn't answer. {NEEDS}")
    if answer[0] != OK:
        sys.exit({CLOSED: "The RS41 screen isn't open: add --open, or press F + 9 on the radio",
                  BUSY: "The radio is transmitting"}.get(answer[0], "The radio only takes 400 to 406 MHz"))
    return struct.unpack_from("<I", answer, 4)[0] / 100000


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port")
    parser.add_argument("file", nargs="?", help="where the radio's text goes (default: rs41-log-DATE.txt, or nowhere with --json)")
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--open", action="store_true", help="open the RS41 screen")
    parser.add_argument("--close", action="store_true", help="close it, and stop")
    parser.add_argument("--freq", type=float, metavar="MHZ", help="400 to 406")
    parser.add_argument("--seconds", type=float, help="stop after so long")
    args = parser.parse_args()
    if args.close and (args.open or args.freq is not None):
        parser.error("--close goes alone")
    if args.freq is not None and not 400 <= args.freq <= 406:
        parser.error("--freq is 400 to 406 MHz")

    link = Link(args.port)
    out = None
    try:
        if args.close:
            screen(link, CLOSE)
            print("The RS41 screen is closed")
            return
        if args.open:
            screen(link, OPEN)
        if args.open or args.freq is not None:
            mhz = tune(link, args.freq or 0)
            print(json.dumps({"event": "screen", "open": True, "freq_mhz": mhz}) if args.json
                  else f"The RS41 screen is open, on {mhz:.4f} MHz", flush=True)

        path = args.file or (None if args.json else time.strftime("rs41-log-%Y%m%d-%H%M%S.txt"))
        if path:
            out = open(path, "a", encoding="ascii")
        if not args.json:
            print(f"Listening on {args.port}, saving to {path}. Ctrl-C to stop", flush=True)
        parsed = Parser()
        for line in link.listen(args.seconds):
            if out:
                out.write(f"{time.strftime('%H:%M:%S')} {line}\n")
                out.flush()
            if not args.json:
                print(line if len(line) <= 160 else line[:157] + "...", flush=True)
            elif record := parsed.feed(line):
                print(json.dumps({"received": time.strftime("%Y-%m-%dT%H:%M:%S"), **record}), flush=True)
    except KeyboardInterrupt:
        print()
    finally:
        if out:
            out.close()
        link.close()


if __name__ == "__main__":
    main()
