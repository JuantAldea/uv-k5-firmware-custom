# APRS for the Quansheng UV-K5 (no external TNC)

This firmware turns a UV-K5/K6/5R into a self-contained **APRS station** — it
transmits and receives 1200 baud Bell 202 (AX.25) packets using only the radio's
BK4819 chip. No sound card, no TNC, no phone app required to be on the air.

Verified on-air between two UV-K5s and against the live 144.800 MHz network.

> **Licensed amateurs only.** APRS transmits on amateur frequencies. You must
> hold a valid amateur licence and set **your own callsign** before the radio
> will transmit — a fresh/reset radio ships as `N0CALL` and refuses to key up
> until you configure a real callsign. Transmitting is limited to amateur bands
> by default (see *Band restriction* below).

## What it does

- **Beacon** your position (manual, or automatic on an interval — "keep-alive").
- **Receive & decode** packets off the air (standard, Mic-E, and base-91
  compressed positions) and show the sender + position on screen.
- **Messaging** — send short APRS text messages; an incoming message to your
  callsign pops a box over any screen, dismissed by any key.
- **PC / phone control** over USB (see *Companion tools*).

## Compatibility: which receivers decode our transmissions

Since 2026-12-30 the radio sends real Bell 202 tones, 1200/2200 Hz: the processor
switches the BK4819's tone generator between them at every bit (`app/aprs_tones.c`).

Before that it used the chip's own FSK modem, which only has 1200/1800 Hz (its
1200/2400 Hz mode produced no 2400 Hz tone at all). Software demodulators such as Dire
Wolf and this firmware's own receiver took those packets, but hardware TNCs didn't,
and neither did an RT-950 PRO: see the results below. This was
[issue #1](https://github.com/bcanata/uv-k5-firmware-ta1js/issues/1).

| Receiver | New tones |
|---|---|
| RT-950 PRO (ferrite 0.9.18) | decodes them, tested on the air |
| Another UV-K5 with this firmware | should, since it receives standard APRS stations; not tested |
| Kenwood TH-D7x / D74 / D75, Yaesu with an internal TNC | the tones are now the standard ones; not tested |

**Receiving** hasn't changed: the radio decodes standard Bell 202 traffic.

### Test build: which tones does a receiver decode?

`make ENABLE_APRS_TX_TEST=1` gives an image whose F + 9 opens a sender of
made-up, numbered packets: item `TEST0001`, a balloon at 45 N 93 W, 10000 m, with
no digipeater path. The packet's comment says how it was sent, such as
`#12 TONES 66 P1`. It is for the bench only: use a dummy load or the lowest power,
and a frequency away from the live APRS channels.

| Key | |
|---|---|
| PTT, held | a packet at once, then one every 4 s |
| MENU | real 1200/2200 Hz tones, or the chip's modem as the firmware used before |
| `*` | level of the tones (their deviation): 48, 66, 96 |
| side keys | trim the clock that times the tones' bits, 0.5% a press |
| UP / DOWN | power 1 to 7: see below |
| six digits | frequency in kHz (`144900`); starts at `APRS_TX_TEST_FREQUENCY` |
| EXIT | leave |

A PC can do it instead, over the programming cable. The script opens the screen
from the radio's main one, sends one packet at a time, at power 1 unless told
otherwise, and prints each with the time, to compare with what the receiver shows:

```bash
python3 utils/aprs_test.py /dev/ttyUSB0 --status
python3 utils/aprs_test.py /dev/ttyUSB0 --freq 144.9 --tones 48,66,96,modem --count 5
python3 utils/aprs_test.py /dev/ttyUSB0 --power 1,2,3 --count 3
```

If the radio refuses to transmit, the script says why. The PC's normal APRS and
remote control commands are left out of this build.

How strong the power levels are was measured on 402.5 MHz only, at a receiver
without an antenna on the same table. 2 m is weaker: on 144.900 MHz the spectrum of
an RT-950 PRO showed the packets from power 5 on, and nothing at 1 to 4. At power 5
it got them at -42 to -49 dBm and decoded five of five (TONES 66, no trim).

| Power | Amplifier | There |
|---|---|---|
| 1, 2 | off: only what leaks through | -86, -78 dBm |
| 3 | on, without bias | -46 dBm |
| 4, 5, 6 | a quarter, half, three quarters of 7's bias | -46, -42 dBm, not measured |
| 7 | the radio's lowest normal power, LOW1 | -12 dBm, too much for it |

It needs a callsign in the menu's `Call`. The tones' bits are timed by the
processor, whose oscillator isn't a crystal. `CLOCK` shows the speed the sender
goes by, in kHz; exactly 48000 may mean that the factory's measurement isn't
available. If nothing decodes, try the side keys. The modem doesn't depend on it.

On the air so far, on 144.900 MHz to an RT-950 PRO running ferrite 0.9.18 (2026-12-30):

| Power | At the RT-950 | Real tones (66) | Chip's modem |
|---|---|---|---|
| 5 | -42 to -49 dBm | 10 of 10 decoded | 0 of 5 |
| 4 | about -55 dBm, squelch mostly closed | 0 of 5 | 0 of 5 |

### Testing the relay on a table

`make ENABLE_RS41=1 ENABLE_RS41_RELAY_TEST=1` gives the RS41 image with 9 on the Sonde
screen (F + 9) relaying a made-up fix, `TEST0001`, on the main screen's frequency. In
this image `APRS_BENCH_POWER` is 5: every APRS packet, the automatic beacon too, goes
out at power 5 of the table above whatever the VFO is set to, and without a digipeater
path, so that nothing repeats it. Talking (PTT on the main screen) still uses the VFO's
own power. `APRS_BENCH_POWER=3` to `7` does the same for any other image. For the
bench only.

A decoded sonde is relayed in it too, with the relay switched on (PTT), but
`RS41_RELAY_TEST_WAIT` (8) seconds after its frame, so that one RT-950 PRO can send the
RS41 frame and then go back to its APRS screen for the relay. The title counts them
down, `SONDE8` to `SONDE1`; PTT meanwhile calls it off. The normal image relays at once.

An RT-950 PRO decoded a relayed made-up fix at -48 dBm, and then its own RS41 frame's
position relayed back to it (2026-12-30). ferrite lists it under
the relaying station's callsign, and goes on showing that station's last comment,
because a relayed fix has none.

## Building

APRS is on by default in this edition:

```bash
make                     # APRS edition (arm-none-eabi-gcc 10.3.1)
```

To fit the 60 KB flash, this edition disables VOX, TX1750, the mic audio bar,
the small-bold font, the RX/TX timer, sleep, FM radio and the spectrum analyzer.
Build a plain radio without APRS with `make ENABLE_APRS=0` (re-enable those
features as desired).

Flags:
- `ENABLE_APRS_TX`, `ENABLE_APRS_RX`, `ENABLE_APRS_TX_PC`, `ENABLE_APRS_RX_PC` (default
  1) — sending, receiving, and a PC doing either: see the README, which also has the
  RS41 ones and what fits together.
- `ENABLE_APRS` (default 1) — `0` leaves out all of it.
- `ENABLE_APRS_MSG` (default 1, 0 with RS41) — composing messages, and RdMsg.
- `ENABLE_AMATEUR_BAND_ONLY` (default 1) — restrict the VFO/TX to the Turkish
  amateur allocations reachable by the radio (17 m, 15 m, 12 m, 10 m, 6 m, 2 m,
  430–440 MHz, 23 cm). Set `=0` to remove the restriction. **It also turns
  `ENABLE_FEAT_F4HWN_RESUME_STATE` off**, because that combination is 76 bytes
  short of holding the message slot: the amateur image comes up on its
  configured channel rather than the one it was last left on. The all-band
  image keeps resume-state.

Every other flag's flash cost is measured in
[`flash-budget.md`](flash-budget.md) — check it before turning anything on, and
re-measure with `sh utils/flag_cost_sweep.sh` if you change the baseline.

## Menu items

The APRS group is the **first eleven items** of the menu, so it is reachable without scrolling:

| Item | Meaning |
|------|---------|
| APRS | Enable RX listening (and, with Intv > 0, auto-beacon) |
| Intv | Auto-beacon interval, minutes. **OFF** = no auto-beacon (RX only) |
| Call | Your callsign (≤ 6 chars) |
| SSID | 0–15 |
| Loc  | 15-digit location code (generate it with the web tool below) |
| Cmnt | Beacon comment |
| MsgTo| Message destination, **callsign *and* SSID** (e.g. `VA3EMQ-7`) |
| Msg  | Message text |
| Send | Sends the message to MsgTo **the moment you press MENU** (the value area shows `SEND MESSAGE`) |
| RdMsg | Shows the last message addressed to you again **the moment you press MENU** (shows `LAST MSG`) |
| BEACON | Transmits one position beacon **the moment you press MENU** (shows `SEND BEACON`) |

**Text entry** (Call/Cmnt/MsgTo/Msg): two digits per character —
`00`–`09` digits, `10`–`35` = A–Z, `36` space, `37`–`45` punctuation
(`-./?!@:,'`). The web tool encodes text for you. **MENU** saves the field as
soon as you press it, however few characters you typed; **EXIT** backspaces
(and leaves the field unchanged at position 0).

Callsign/SSID/location/message-target persist in EEPROM; comment and message
text reset to defaults on power-up.

### Messaging details

- **MsgTo must carry the other station's SSID.** A message to `VA3EMQ` is not a
  message to `VA3EMQ-7`: the receiving radio compares the address against its
  own callsign *including* the SSID and silently ignores anything else — the
  packet is received and decoded, it just never appears as a message. The `-`
  is code `37` in the two-digit entry above.
- **Replying is automatic:** when a message addressed to you arrives, MsgTo is
  set to the sender's full callsign-SSID (exactly as shown in the message box),
  so a reply only needs Msg + Send. This is RAM only — the stored MsgTo comes
  back on the next power-up.
- **Line numbers and acknowledgements:** outgoing messages carry a `{nn` line
  number, so the receiving station acknowledges them. The ack arrives as
  `THEIRCALL-n>ackNN` in the message box — that is the delivery confirmation.
  Incoming numbered messages are acked automatically within ~0.5 s.
- **One message is kept, and only until the next one or the next boot.** A
  message addressed to you is shown for 30 seconds (or until you press a key),
  and the text then stays in RAM so **RdMsg** can call it back up — useful when
  the box times out while the radio is in your pocket. It is a single slot: the
  next message addressed to you replaces it, and a power cycle clears it
  (`NO MESSAGE`). An incoming `ack` is displayed but never stored, so RdMsg
  always brings back the last real message rather than a delivery receipt.
  Decoded position packets are not stored at all.

  There is still no inbox and no history, and EEPROM holds only your settings
  (callsign, SSID, position, interval, reply target), never traffic — even the
  message *you* typed into `Msg` is cleared at boot. That is a space decision,
  not an oversight: the APRS settings occupy two 16-byte EEPROM rows with four
  spare bytes between them, and this one RAM slot already cost 156 bytes of
  flash — enough that the amateur image had to give up resume-state to hold it.
  A real inbox needs both.

  If you want a log, keep it on the computer or phone instead — both companion
  tools below record every decoded packet and every message, and they persist
  between visits.

## Companion tools (open source, in `utils/`)

Hosted (Chrome; iOS unsupported — its browsers lack Web Serial/WebUSB):

- **Code generator** — phone GPS → 15-digit `Loc` code, plus callsign/message
  codes. Works on any phone, no cable.
- **Web beacon** — beacons your live GPS position through the radio over USB
  (Web Serial on desktop, WebUSB/OTG on Android), with SmartBeaconing
  (speed-scaled rate + corner pegging) for live tracking while moving.

Local scripts (Python + pyserial):

- `utils/aprs_pc.py <port> beacon|position|msg|raw` — send from a PC. It says so if the
  radio refused.
- `utils/aprs_pc.py <port> monitor [--json]|status|listen` — the received packets,
  parsed: addresses, path, type, position (uncompressed, compressed or Mic-E), altitude,
  comment and the raw bytes. The radio decodes packets of up to 78 bytes, addresses
  included, and leaves longer ones out. `listen on` also starts the automatic beacon if
  Intv has one.
- `utils/aprs_test.py <port>` — make a test build send (see above).
- `utils/k5flash.py <port> f4hwn.bin '*F4HWN <ver>'` — flash over USB.
- `utils/aprs_hdlc_test.c` — host-side self-test of the encoder, RX decoder and
  position parsers (`cc -o t utils/aprs_hdlc_test.c && ./t`).
- `utils/aprs_tones_test.c` — the same for the tones: runs
  `app/aprs_tones.c` against a pretended chip and clock (command in the file).

## How it works (short version)

TX builds an AX.25 UI frame, software-encodes HDLC (flags, bit stuffing, NRZI,
FCS), and sends it by switching the BK4819's tone generator between 1200 and 2200 Hz.
RX arms the FSK engine on the NRZI flag pattern, captures raw bits, then
software-decodes and parses. See `CLAUDE.md` for the register-level detail and
the on-air verification notes.

## Credits

Sending with switched tones as in BD1EEA's LerwinB/uv-k6v3-aprs; hardware-FSK receiving
informed by gvJaime/uv-k5-firmware-aprs; position
parsers ported from F4JTV/aprs_decoder; built on the F4HWN / egzumer /
OneOfEleven / DualTachyon firmware lineage.
