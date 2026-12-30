#!/usr/bin/env python3
"""What an RT-950 PRO with ferrite receives: did our APRS packet get there, and how strong?

    rt950.py /dev/ttyUSB0               its status and the stations it has heard
    rt950.py /dev/ttyUSB0 --watch       the signal while there is one, and new stations as
                                        they come; ends 5 s after the first, or after 5 min

Only reads, changes nothing on the radio. Talks to it with ferrite's own
tools/ferrite_link.py: --ferrite says where that is, if not in ~/projects/ferrite.

Positions are rounded to whole degrees, since one may be your own; --exact shows them.
"""
import argparse
import os
import struct
import sys
import time

APRS_SLOT = 2                                           # slot C: the one ferrite does APRS on
SLOT_STATE, SLOT_SIZE = 16, 29                          # in the reply to STATE
SQUELCH_OPEN, NO_SIGNAL = 4, -32768


def now():
    return time.strftime("%H:%M:%S") + f".{int(time.time() % 1 * 1000):03d}"


def heard(f, link, exact):
    stations, count = [], None
    while count is None or len(stations) < count:
        answer = link.ok(f.HEARD, bytes([len(stations)]))
        count, rest = answer[0], answer[1:]
        if not rest:
            break
        while rest:
            s, rest = f.parse_station(rest)
            place = "no position"
            if "pos" in s:
                place = ("{:.5f}, {:.5f}" if exact else "about {:.0f}, {:.0f}").format(*s["pos"])
            # Without how long ago, or the list would always look new
            stations.append((f"{s['call']}  {s['times']} times, {place}, "
                             f"{str(s['alt_m']) + ' m' if s.get('alt_m') is not None else 'no altitude'}, "
                             f"via {s['via'] or 'nobody'}  {s['comment']}", f.ago(s["ago_s"])))
    return stations


def signal(f, link):
    """dBm, or None with the squelch closed"""
    slot = link.ok(f.STATE)[SLOT_STATE + APRS_SLOT * SLOT_SIZE:][:SLOT_SIZE]
    level = struct.unpack_from("<h", slot, 11)[0]
    return level if slot[0] & SQUELCH_OPEN and level != NO_SIGNAL else None


def watch(f, link, exact):
    known, levels, first, looked = {s for s, _ in heard(f, link, exact)}, [], None, 0
    print(f"{now()}  watching, {len(known)} stations heard before", flush=True)
    end = time.time() + 300
    while time.time() < end and not (first and time.time() - first > 5):
        level = signal(f, link)
        if level is not None:
            levels.append(level)
            first = first or time.time()
        elif levels:
            print(f"{now()}  signal {sorted(levels)[len(levels) // 2]} dBm ({min(levels)} to {max(levels)})", flush=True)
            levels = []
        if not levels and time.time() - looked > 0.5:
            looked = time.time()
            for station, _ in heard(f, link, exact):
                if station not in known:
                    print(f"{now()}  heard {station}", flush=True)
                    known.add(station)
                    first = first or time.time()
        time.sleep(0.04)
    if not first:
        print(f"{now()}  nothing in 5 minutes")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port")
    parser.add_argument("--watch", action="store_true")
    parser.add_argument("--exact", action="store_true", help="positions as they are")
    parser.add_argument("--ferrite", default="~/projects/ferrite", metavar="DIR")
    args = parser.parse_args()

    sys.path.insert(0, os.path.join(os.path.expanduser(args.ferrite), "tools"))
    sys.dont_write_bytecode = True                      # nothing of ours in that project
    try:
        import ferrite_link as f
    except ImportError as e:
        sys.exit(f"{e}. Say where ferrite is with --ferrite")

    port = f.Port(args.port)
    link = f.Link(port)
    try:
        link.hello()
        if args.watch:
            watch(f, link, args.exact)
            return
        radio = f.Radio.__new__(f.Radio)                # its __init__ would open the port again
        radio.port, radio.link = port, link
        print(radio.status_text().strip())
        for station, ago in heard(f, link, args.exact):
            print(f"heard {station}  ({ago})")
    except KeyboardInterrupt:
        print()
    finally:
        port.close()


if __name__ == "__main__":
    main()
