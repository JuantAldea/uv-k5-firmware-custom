#!/usr/bin/env python3
"""Make a UV-K5 with an ENABLE_APRS_TX_TEST=1 build send numbered APRS packets.

    aprs_test.py /dev/ttyUSB0 --status                  what it is set to; sends nothing
    aprs_test.py /dev/ttyUSB0                           five packets, tones at level 66
    aprs_test.py /dev/ttyUSB0 --tones 48,66,96,modem    five with each
    aprs_test.py /dev/ttyUSB0 --power 1,2,3 --count 3   three at each power

It opens the APRS test screen itself if the radio is on its main screen. Each line
printed is a packet that went out, with the comment the receiver should show and
the time. The radio sends one only when told to, so it stops with this program:
at the end, on Ctrl-C, or after EXIT on the radio.

The power goes from 1 to 7, and is 1 unless --power says otherwise, whatever the
radio's screen was on. On 402.5 MHz a receiver without an antenna on the same table
got -86 dBm at 1, -78 at 2, -46 at 3 and 4, -42 at 5 and -12 at 7, which is the
radio's lowest normal power and was too much for it. 2 m is weaker: an RT-950 PRO's
spectrum showed the packets on 144.900 MHz from 5 on, and nothing at 1 to 4.

Transmit only where you are authorized to. Needs pyserial.
"""
import argparse
import itertools
import re
import struct
import sys
import time

from k5link import OBFUSCATION, Cable, crc16

COMMAND, REPLY = 0x0740, "<4BHHIIBBBb10sBx20s20s"     # app/aprs_tx_test.h
STATUS, OPEN, SEND = range(3)
OK, CLOSED, BUSY, RANGE = range(4)
NONE, WAITING, SENT, REFUSED = range(4)
F_LOCKS = ("DEFAULT+", "FCC HAM", "CA HAM", "CE HAM", "GB HAM", "137-174 400-430", "137-174 400-438", "DISABLE ALL", "UNLOCK ALL")
PACKET_S = 1.0                                          # to key up and send one
BIT_US = 833


class Reply:
    def __init__(self, data):
        (_, self.result, self.open, self.state, self.number, self.late_us, freq, self.clock, self.power, lock, self.level,
         self.trim, call, ssid, *text) = struct.unpack(REPLY, data)
        self.mhz = freq / 100000
        self.lock = F_LOCKS[lock] if lock < len(F_LOCKS) else f"number {lock}"
        self.call = self.string(call) and f"{self.string(call)}-{ssid}"
        self.text = [self.string(t) for t in text]

    @staticmethod
    def string(b):
        return b.split(b"\0")[0].decode("ascii", "replace")


class TestRadio(Cable):
    token = int(time.time()) % 256                      # not the last run's
    answered = False

    def ask(self, action, number=0, level=0, trim=0, mhz=0.0, power=1):
        """The reply. Asking again does no harm: the radio knows a packet by its number."""
        self.token = (self.token + 1) % 256
        data = struct.pack("<BBHBbBxI", action, self.token, number, level, trim, power, round(mhz * 100000))
        for _ in range(4):
            self.write(COMMAND, data)
            got, end = b"", time.monotonic() + 1.5      # it hears nothing while it sends
            while time.monotonic() < end:
                got += self.port.read(max(1, self.port.in_waiting))
                size = 4 + struct.calcsize(REPLY) + 4   # ID and length before it, CRC and padding after
                for m in re.finditer(re.escape(b"\xAB\xCD" + struct.pack("<H", size)), got):
                    r = bytes(b ^ OBFUSCATION[i % 16] for i, b in enumerate(got[m.end():m.end() + size]))
                    if (len(r) == size and r[:2] == struct.pack("<H", COMMAND + 1) and r[4] == self.token
                            and r[-4:-2] == struct.pack("<H", crc16(r[4:-4], 0))):
                        self.answered = True
                        return Reply(r[4:-4])
            self.lost += 1
        sys.exit("The radio doesn't answer. Is it on, with a new enough ENABLE_APRS_TX_TEST=1 image, and the cable in?")


def show(r):
    print(f"Test screen {'open' if r.open else 'closed'}, {r.mhz:.4f} MHz, power {r.power}, "
          + (f"tones at level {r.level}, clock {r.clock / 1000:.0f} kHz {r.trim / 2:+.1f}%" if r.level else "modem"))
    print(f"Callsign {r.call or 'not set: the radio will not send. Set Call in its menu'}, F Lock {r.lock}")
    if r.state in (SENT, REFUSED):
        print(f"Last packet, #{r.number}: {' '.join(r.text)}")


def open_screen(radio):
    for _ in range(10):
        r = radio.ask(OPEN)
        if r.open:
            return r
        if r.result == BUSY:
            sys.exit("The radio is scanning, sending, or not on its main screen: press EXIT on it, or open the test screen with F + 9")
        time.sleep(0.2)
    sys.exit("The test screen didn't open: open it with F + 9")


def send(args, radio):
    r = open_screen(radio)
    mhz = args.freq or r.mhz
    print(f"Sending on {mhz:.4f} MHz at power {', '.join(map(str, args.power))} as {r.call or '(no callsign)'}", flush=True)
    due = time.monotonic()
    for power, level in itertools.product(args.power, args.tones):
        for _ in range(args.count):
            time.sleep(max(0, due - time.monotonic()))
            due = time.monotonic() + args.every
            r = radio.ask(STATUS)                       # someone may have sent with PTT
            number = r.number % 999 + 1
            at = time.strftime("%H:%M:%S")
            r = radio.ask(SEND, number, level, round(args.trim * 2), mhz, power)
            if r.result == RANGE:
                sys.exit("The radio didn't take these settings")
            if r.result == OK and r.power != power:
                sys.exit(f"This radio's image can't set the power from here: it sent at power {r.power}. Flash a newer one")
            if r.result == OK:
                time.sleep(PACKET_S)
                r = radio.ask(STATUS)
            if not r.open:
                sys.exit("Stopped: the test screen was closed on the radio")
            if r.state == REFUSED:
                why = " ".join(r.text).removeprefix("TX REFUSED: ")
                sys.exit(f"The radio refused to transmit: {why}" + (f" (F Lock is {r.lock})" if "LOCKED" in why else ""))
            if r.state != SENT or r.number != number:
                sys.exit(f"Packet #{number} got lost: the radio is at #{r.number}")
            what = (f"#{number} TONES {level} P{power}" + (f" {args.trim:+.1f}%" if args.trim else "")) if level else f"#{number} MODEM P{power}"
            print(f"{at}  {what}" + (f"  tones {'on time' if r.late_us < BIT_US / 2 else 'LATE'}, {r.late_us} us" if level else ""), flush=True)


def tones(text):
    levels = [0 if t.strip().lower() == "modem" else int(t) for t in text.split(",")]
    if not all(0 <= n <= 99 for n in levels) or any(t.strip() == "0" for t in text.split(",")):
        raise ValueError
    return levels


def powers(text):
    levels = [int(t) for t in text.split(",")]
    if not all(1 <= n <= 7 for n in levels):
        raise ValueError
    return levels


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("port")
    p.add_argument("--status", action="store_true", help="only show what the radio is set to")
    p.add_argument("--tones", type=tones, default=[66], metavar="LIST",
                   help="levels of the 1200/2200 Hz tones, 1 to 99 (their deviation), or modem for the chip's 1200/1800 Hz (default 66)")
    p.add_argument("--power", type=powers, default=[1], metavar="LIST", help="1 to 7 (default 1, the least)")
    p.add_argument("--count", type=int, default=5, help="packets with each (default 5)")
    p.add_argument("--every", type=float, default=4, metavar="S", help="seconds from one packet to the next (default 4)")
    p.add_argument("--freq", type=float, metavar="MHZ", help="default: what the test screen is on")
    p.add_argument("--trim", type=float, default=0, metavar="PERCENT", help="-2 to 2 in steps of 0.5: of the clock that times the tones' bits")
    args = p.parse_args()
    if args.freq is not None and not 18 <= args.freq <= 660:
        p.error(f"--freq is in MHz, 18 to 660, not {args.freq:g}")
    if abs(args.trim) > 2 or args.trim * 2 % 1:
        p.error("--trim goes from -2 to 2 in steps of 0.5")
    if args.count < 1 or args.every < 2:
        p.error("--count is at least 1, --every at least 2")

    radio = TestRadio(args.port)
    try:
        if args.status:
            show(radio.ask(STATUS))
        else:
            send(args, radio)
    except KeyboardInterrupt:
        print("\nStopped")
    finally:
        if radio.lost and radio.answered:
            print(f"{radio.lost} commands or replies were lost on the cable", flush=True)
        radio.close()


if __name__ == "__main__":
    main()
