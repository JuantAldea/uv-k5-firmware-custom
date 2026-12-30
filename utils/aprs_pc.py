#!/usr/bin/env python3
"""APRS from a PC, with a UV-K5 on the programming cable.

Receiving, with ENABLE_APRS_RX_PC (doesn't transmit):
    aprs_pc.py /dev/ttyUSB0 status                  is it listening, where, and what has it decoded
    aprs_pc.py /dev/ttyUSB0 monitor                 the packets as they arrive
    aprs_pc.py /dev/ttyUSB0 monitor --json          a JSON object a line, for another program
    aprs_pc.py /dev/ttyUSB0 listen on               switch listening on or off

Sending, with ENABLE_APRS_TX_PC (transmits at once, on the main screen's frequency and power):
    aprs_pc.py /dev/ttyUSB0 beacon                  the position saved in the radio
    aprs_pc.py /dev/ttyUSB0 position 45.0 -93.0     another position
    aprs_pc.py /dev/ttyUSB0 msg N0CALL-7 hello      a message
    aprs_pc.py /dev/ttyUSB0 raw "N0CALL-7>APRS,WIDE1-1:>testing"

"listen on" also starts the automatic beacon, if the radio's Intv menu has one: it
transmits some 15 s later, and then every time that is set.

The radio decodes packets of up to 78 bytes, addresses included, and leaves longer
ones out. Needs pyserial.
"""
import argparse
import json
import struct
import sys
import time

from k5link import Link, build_frame, pack_position, parse_frame

RAW_MAX = 150                                           # APRS_RAWTX_MAX
MODES = ("FM", "AM", "USB", "BYP", "RAW")


def reply(answer, needs):
    if answer is None:
        sys.exit(f"The radio doesn't answer. Is it on, on its main screen, and is its image built with {needs}=1?")
    return answer


def sent(answer, what):
    if not reply(answer, "ENABLE_APRS_TX_PC")[0]:
        sys.exit("The radio didn't send it. It refuses without a callsign, while it is transmitting or has "
                 "just sent, and on a frequency where F Lock doesn't let it transmit")
    print(what)


def status(link):
    freq, captures, decoded, on, mode, rssi = struct.unpack_from("<IHHBBh", reply(
        link.request(0x070A), "ENABLE_APRS_RX_PC"))
    return {"listening": bool(on), "freq_mhz": freq / 100000, "mode": MODES[mode] if mode < len(MODES) else str(mode),
            "rssi_dbm": rssi, "captures": captures, "decoded": decoded}


def packets(link, seconds=None):
    for line in link.listen(seconds):
        if line.startswith("APRSRAW:"):
            try:
                p = parse_frame(bytes.fromhex(line[8:]))
            except ValueError:                          # a letter lost on the cable
                p = None
            if p:
                yield {"received": time.strftime("%Y-%m-%dT%H:%M:%S"), **p}


def monitor(link, args):
    if not args.json:
        s = status(link)
        print(f"{s['freq_mhz']:.4f} MHz, {'listening' if s['listening'] else 'NOT listening: use listen on'}. Ctrl-C to stop",
              flush=True)
    for p in packets(link, args.seconds):
        if args.json:
            print(json.dumps(p), flush=True)
            continue
        print(f"{p['received'][11:]}  {p['tnc2']}")
        details = [p["type"]]
        details += [f"{k} {p[k]}" for k in ("name", "addressee", "number") if k in p]
        if "lat" in p:
            details.append(f"{p['lat']:.5f}, {p['lon']:.5f}")
        details += [f"{p[k]:g} {unit}" for k, unit in (("alt_m", "m"), ("speed_ms", "m/s"), ("course_deg", "degrees")) if k in p]
        print("          " + ", ".join(details), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port")
    does = parser.add_subparsers(dest="does", required=True, metavar="command")
    p = does.add_parser("status")
    p.add_argument("--json", action="store_true")
    p = does.add_parser("monitor")
    p.add_argument("--json", action="store_true")
    p.add_argument("--seconds", type=float, help="stop after so long")
    does.add_parser("listen").add_argument("on", choices=("on", "off"))
    does.add_parser("beacon")
    p = does.add_parser("position")
    p.add_argument("lat", type=float)
    p.add_argument("lon", type=float)
    p = does.add_parser("msg")
    p.add_argument("to")
    p.add_argument("text", nargs="+")
    does.add_parser("raw").add_argument("packet", help='"FROM>TO,PATH:text"')
    args = parser.parse_args()

    # Whatever can be wrong is found before the port is opened
    data = b""
    try:
        if args.does == "position":
            data = pack_position(args.lat, args.lon)
        elif args.does == "msg":
            to, text = args.to.upper().encode("ascii"), " ".join(args.text).encode("ascii")
            if len(to) > 9 or len(text) > 30:
                raise ValueError("up to 9 characters for the callsign and 30 for the text")
            data = to.ljust(10, b"\0") + text.ljust(30, b"\0")
        elif args.does == "raw":
            data = build_frame(args.packet)
            if len(data) > RAW_MAX:
                raise ValueError(f"the packet has {len(data)} bytes, and {RAW_MAX} is the most the radio takes")
    except UnicodeEncodeError:
        sys.exit("Only plain ASCII letters")
    except ValueError as e:
        sys.exit(str(e))

    link = Link(args.port)
    try:
        if args.does == "status":
            s = status(link)
            print(json.dumps(s) if args.json else
                  f"{'Listening' if s['listening'] else 'Not listening'}, {s['freq_mhz']:.4f} MHz {s['mode']}, "
                  f"{s['rssi_dbm']} dBm, {s['captures']} captures, {s['decoded']} packets decoded since power-on")
        elif args.does == "monitor":
            monitor(link, args)
        elif args.does == "listen":
            reply(link.request(0x0706, bytes([args.on == "on", 0, 0, 0])), "ENABLE_APRS_RX_PC")
            print(f"Listening is {args.on}")
        # These transmit, so they are asked for once only
        elif args.does == "beacon":
            sent(link.request(0x0702, tries=1, wait=4), "Beacon sent")
        elif args.does == "position":
            sent(link.request(0x0704, data, tries=1, wait=4), f"Position {args.lat:.5f}, {args.lon:.5f} sent")
        elif args.does == "msg":
            sent(link.request(0x0700, data, tries=1, wait=4), f"Message to {args.to.upper()} sent")
        elif args.does == "raw":
            sent(link.request(0x0708, data, tries=1, wait=4), "Packet handed to the radio, which sends it now")
    except KeyboardInterrupt:
        print()
    finally:
        link.close()


if __name__ == "__main__":
    main()
