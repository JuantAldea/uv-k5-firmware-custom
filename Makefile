
# compile options (see README.md for descriptions)
# 0 = disable
# 1 = enable

# ---- STOCK QUANSHENG FEATURES ----
ENABLE_FMRADIO                  ?= 0
ENABLE_UART                     ?= 1
ENABLE_AIRCOPY                  ?= 0
ENABLE_NOAA                     ?= 0
ENABLE_VOICE                    ?= 0
ENABLE_VOX                      ?= 0
ENABLE_ALARM                    ?= 0
ENABLE_TX1750                   ?= 0
ENABLE_PWRON_PASSWORD           ?= 0
ENABLE_DTMF_CALLING             ?= 0
ENABLE_FLASHLIGHT               ?= 0

# ---- CUSTOM MODS ----
ENABLE_SPECTRUM                 ?= 0
ENABLE_BIG_FREQ                 ?= 1
ENABLE_SMALL_BOLD               ?= 0
ENABLE_CUSTOM_MENU_LAYOUT       ?= 1
ENABLE_KEEP_MEM_NAME            ?= 1
ENABLE_WIDE_RX                  ?= 1
ENABLE_AMATEUR_BAND_ONLY        ?= 0
ENABLE_TX_WHEN_AM               ?= 0
ENABLE_F_CAL_MENU               ?= 0
ENABLE_CTCSS_TAIL_PHASE_SHIFT   ?= 0
ENABLE_BOOT_BEEPS               ?= 0
ENABLE_SHOW_CHARGE_LEVEL        ?= 0
ENABLE_REVERSE_BAT_SYMBOL       ?= 0
ENABLE_NO_CODE_SCAN_TIMEOUT     ?= 1
ENABLE_AM_FIX                   ?= 1
ENABLE_SQUELCH_MORE_SENSITIVE   ?= 1
ENABLE_FASTER_CHANNEL_SCAN      ?= 1
ENABLE_RSSI_BAR                 ?= 1
ENABLE_AUDIO_BAR                ?= 0
ENABLE_COPY_CHAN_TO_VFO         ?= 1
ENABLE_REDUCE_LOW_MID_TX_POWER  ?= 0
ENABLE_BYP_RAW_DEMODULATORS     ?= 0
ENABLE_BLMIN_TMP_OFF            ?= 0
ENABLE_SCAN_RANGES              ?= 1

# ---- APRS ----
# Four features, each on (1) or off (0) by itself:
#
#   ENABLE_APRS_TX      send APRS: beacons, and messages (ENABLE_APRS_MSG)
#   ENABLE_APRS_RX      receive APRS: decode and show it, and acknowledge messages
#   ENABLE_APRS_TX_PC   a PC sends APRS packets, over the cable: utils/aprs_pc.py
#   ENABLE_APRS_RX_PC   a PC gets the received APRS packets: utils/aprs_pc.py
#
# A feature turns on what it can't do without: each _PC needs the one it is named
# after. `make features` shows what a command line gives, without building it.
# ENABLE_APRS=0 leaves out all of them. ENABLE_RS41 below has no room for receiving
# APRS, nor for messages.
ENABLE_APRS                     ?= 1
ENABLE_APRS_TX                  ?= $(ENABLE_APRS)
ENABLE_APRS_RX                  ?= $(ENABLE_APRS)
ENABLE_APRS_TX_PC               ?= $(if $(filter 1,$(ENABLE_UART)),$(ENABLE_APRS_TX),0)
ENABLE_APRS_RX_PC               ?= $(if $(filter 1,$(ENABLE_UART)),$(ENABLE_APRS_RX),0)

# Compose and send a free-text APRS message ("MsgTo"/"Msg"/"Send" in the menu), and
# show the last one received again ("RdMsg"). 0.8 KB. Needs ENABLE_APRS_TX.
ENABLE_APRS_MSG                 ?= $(ENABLE_APRS_TX)
# Fill-in digipeater. OFF for shipped images on purpose: it adds traffic to a shared
# channel. (Until 2026-12-30 the radio sent 1200/1800 Hz, which hardware TNCs don't
# decode; now it sends the real 1200/2200 Hz. The digipeater wasn't tried since.)
# Build your own with: make ENABLE_APRS_DIGI=1 (all-band only, see below).
ENABLE_APRS_DIGI                ?= 0
# Throwaway diagnostic build: shows the live BK4819 voice-amplitude reading on
# the radio's own screen, so the microphone can be measured with the cable OUT
# (the accessory jack disconnects the internal mic). Never ship this.
ENABLE_MIC_PROBE                ?= 0
# Acoustic position input: hold a phone to the microphone and let it play the
# coordinates as on-off keyed tone. Off by default — it needs flash the
# amateur image does not have. See the acoustic notes in CLAUDE.md.
ENABLE_APRS_ACOUSTIC            ?= 0
ifeq ($(ENABLE_APRS_ACOUSTIC),1)
    # ~520 bytes, and the all-band image has ~230 spare, so this pays the same
    # way the digipeater does: AM broadcast gain compensation is the least
    # useful thing on a radio dedicated to packet.
    ENABLE_AM_FIX := 0
endif
ifeq ($(ENABLE_APRS_DIGI),1)
    # The digipeater costs ~540 bytes and neither image has that spare, so the
    # build pays for it by dropping AM broadcast gain compensation — the least
    # useful thing on a radio dedicated to packet. Even then it only fits the
    # all-band image; ENABLE_AMATEUR_BAND_ONLY=1 still overflows by ~200 bytes.
    ENABLE_AM_FIX := 0
endif
# Receive and decode RS41 radiosonde telemetry (400-406 MHz GFSK) on its own
# full-screen app, entered with KEY_9, plus a PTT-armed auto-relay of decoded
# fixes out as an APRS Item (see APRS_BeaconItem in aprs_minimal.c). Off by
# default.
#
# It receives through the BK4819's own FSK modem, so the radio needs no change.
# (Until 2026-12-29 it sampled the discriminator on PA8, which needed a wire and
# a capacitor from BK4819 pin 8.)
#
# Flash, measured 2026-12-29 with gcc 16.2.0: 58.9 KB of 60 (61440 bytes), 2.5 KB
# free. This project's own 10.3.1 makes larger code and hasn't been tried since.
#
# Getting even this far took, in order: cutting the stock flags below
# (~1.6KB); rewriting rs41.c's ECEF->lat/lon/heading math to pure integer/
# fixed-point - isqrt64 + CORDIC atan2, see rs41.c - specifically to avoid
# pulling in the Cortex-M0 software-float runtime (~3.2KB); dropping
# ENABLE_APRS_RX plus RS41's own QR screen below (~4.3KB combined); the relay
# feature itself plus its on-screen armed indicator; fixing a real
# pre-existing bug that only shows up with ENABLE_BIG_FREQ=0 (ui/main.c -
# `att` read outside the scope it was declared in, harmless until that macro
# removed the only branch that happened to declare it first) rather than
# just avoiding it - 124 bytes, for free, no feature cost beyond the large
# frequency font; dropping ENABLE_APRS_MSG below (APRS's own free-text
# message send/recall, nothing RS41-specific - ~840 bytes, the single
# biggest cut here); and finally trimming the CORDIC table from the
# already-reduced 22 iterations down to 20 (~11.6m worst-case lat/lon error
# instead of ~3.3m - still under APRS's own ~18m wire-format resolution, but
# with less room than 22+ iterations gave; see the CORDIC_ITERS comment in
# rs41.c, and raise it back first if this build ever gets a few bytes back).
#
# If you don't need the relay, `make ENABLE_RS41=1 ENABLE_RS41_RELAY=0`
# builds a decode-only monitor with 552 more bytes to spare - see the
# ENABLE_RS41_RELAY comment below for why that's worth doing even when flash
# isn't the concern.
# Repair damaged RS41 frames with their Reed-Solomon check bytes. Off by default:
# `make ENABLE_RS41=1 ENABLE_RS41_REPAIR=1` adds it, for 1.7 KB of flash
# and 0.5 KB of RAM.
# On 2026-12-29's recordings it raised the frames with both ID and position from
# 43% to 56%; in simulation it helps more with weak signals. Decoding a damaged
# frame then takes up to 0.3 s, which a sonde that sends every second leaves free.
ENABLE_RS41_REPAIR              ?= 0
# RS41's "scan to open geo: link" QR-code screen (KEY_9 inside the app).
# Off by default even when ENABLE_RS41=1 - the ~1.3KB from miniqr.c plus the
# render code in radiosonde.c is real flash the amateur-band image doesn't
# have to spare (see the ENABLE_RS41 comment above).
ENABLE_RS41_QR                  ?= 0

# Bench test, which found the settings the Sonde app receives with: replaces it
# (F + 9) with app/rs41_modem_test.c, which compares several and counts what each
# catches. Only receives. `make ENABLE_RS41_MODEM_TEST=1` is enough; it turns on
# ENABLE_RS41 itself. NEVER SHIP a build with this on.
ENABLE_RS41_MODEM_TEST          ?= 0
# Serial log of what the Sonde screen receives, for utils/rs41_log.py: signal
# figures once a second, every frame raw and decoded. Transmit only, on the
# programming cable. Off by default for its flash; the modem test needs it.
ENABLE_RS41_LOG                 ?= 0
ifeq ($(ENABLE_RS41_MODEM_TEST),1)
    ENABLE_RS41 := 1
    ENABLE_RS41_LOG := 1
endif
# Auto-relay a decoded fix out over APRS (PTT arms/disarms it - see
# APP_RunRadiosonde in radiosonde.c and APRS_BeaconItem in aprs_minimal.c).
# On by default whenever ENABLE_RS41=1, since that's the point of this
# firmware; `make ENABLE_RS41=1 ENABLE_RS41_RELAY=0` builds a decode-only
# radiosonde monitor instead, for two real reasons, not just the ~400-450
# bytes it saves (APRS_BeaconItem alone is 356 bytes, non-LTO measured):
# receiving RS41 telemetry needs no licence, but transmitting it over APRS
# does, so this lets an unlicensed listener leave the transmit path out
# entirely rather than just trusting the PTT-armed gate never to fire.
# Dev/test aid: KEY_9 injects a fixed, obviously-fake fix (sonde ID
# "TEST0001", 45.000000N/93.000000W, 10000.00m) straight into the decoder's
# output and relays it immediately - bypassing the PTT-armed gate and the
# 30s cooldown (it's a deliberate one-shot action, like the stock firmware's
# own menu "Send"/"BEACON" items, not an automatic transmission) - so the
# whole decode->relay->APRS pipeline can be verified without a real RS41
# signal. Still requires a real callsign (APRS_Configured()); still sets the
# cooldown afterward so repeated presses can't spam the channel. Off by
# default. NEVER SHIP A BUILD WITH THIS ON - this is for bench-testing this
# firmware itself, not for use in the field. Needs ENABLE_RS41_RELAY=1, and
# takes over KEY_9 from ENABLE_RS41_QR if both are somehow on (QR wins;
# ENABLE_RS41_TX_TEST below is third in that priority chain).
ENABLE_RS41_RELAY_TEST          ?= 0
# In that build, a decoded sonde is relayed this many seconds after its frame, 1 to 9,
# counted down on the screen, not at once: the RT-950 PRO that sends the RS41 frame has
# to be back on its APRS screen to receive the relay.
RS41_RELAY_TEST_WAIT            ?= 8
# The power of all APRS packets, for a receiver on the same table, whatever the VFO is
# set to: 3 to 7 as on the ENABLE_APRS_TX_TEST screen (docs/APRS.md), where 7 is the
# lowest normal power. They also go without a digipeater path then, so that nothing
# repeats them. 0 = normal: the VFO's own power, with the path. Talking (PTT on the main
# screen) always uses the VFO's own. 5 is the least an RT-950 PRO decoded on 2 m
# (2026-12-30), so the relay's bench test starts with that.
ifeq ($(ENABLE_RS41_RELAY_TEST),1)
APRS_BENCH_POWER                ?= 5
endif
APRS_BENCH_POWER                ?= 0
# Send RS41: hold PTT on the Sonde screen and it sends a frame a second, like a
# sonde, on the screen's frequency, for testing receivers:
# `make ENABLE_RS41_TX=1`. It sends what a PC gives it over the programming cable
# (utils/rs41_send.py), which can also press PTT. Without a PC it is a pretended
# flight with RS41_TX_ID (8 characters) from the place below, at 12 m/s towards 60
# degrees, climbing 5 m/s. To make room the APRS station is left out. Goes through the normal RADIO_PrepareTX()/TX_freq_check() gate.
# 400-406 MHz is the weather sondes' band, so transmit only where you are
# authorized to, and mind that nearby stations may pass what they hear to public
# maps.
ENABLE_RS41_TX                  ?= 0
RS41_TX_ID                      ?= TEST00K5
RS41_TX_LAT                     ?= 45.0
RS41_TX_LON                     ?= -93.0
RS41_TX_ALT                     ?= 1000.0
# The power it starts with, 1 to 3, for radios side by side on a table without an
# attenuator. An rdzTTGOSonde without an antenna beside it got (2026-12-29, noise
# -100 dBm): 1: -86, 2: -78, 3: -46. The lowest normal level gave -12, too much, so
# there is none above 3. The PC, or up and down while sending, change it. Also for
# ENABLE_RS41_TX_TEST.
RS41_TX_POWER                   ?= 1
# Dev/test aid: PTT on the Sonde screen sends RS41 frames ("TEST0001") at
# RS41_TX_POWER, for another receiver to decode, trying every way the BK4819 might
# manage 4800 baud: its FSK modem, and the processor moving the carrier itself.
# Goes through the normal RADIO_PrepareTX()/TX_freq_check() gate, so an
# ENABLE_AMATEUR_BAND_ONLY=1 build refuses the 400-406 MHz sonde band. Transmit
# only where you are authorized to. NEVER SHIP a build with this on.
# To make room the APRS station is left out: `make ENABLE_RS41_TX_TEST=1` does it
# all, with the serial log.
ENABLE_RS41_TX_TEST             ?= 0
RS41_TX_TEST_FREQUENCY          ?= 40250000
# 0 = every trial in sonde_trials[] (app/radiosonde.c), or the frame number of
# the one to send, once a receiver has shown which it decodes.
RS41_TX_TEST_ONLY               ?= 0
ifeq ($(ENABLE_RS41_TX_TEST),1)
    ENABLE_RS41 := 1
    ENABLE_RS41_LOG := 1
    ENABLE_RS41_TX := 1
endif
ifeq ($(ENABLE_RS41_TX),1)
    ENABLE_RS41 := 1
ifneq ($(ENABLE_RS41_TX_TEST),1)
    ENABLE_RS41_LOG := 1
endif
endif
# Bench test: F + 9 opens a screen that sends numbered APRS packets while PTT is
# held, for another receiver to decode, with real 1200/2200 Hz tones or with the
# chip's modem as the firmware did before: see app/aprs_tx_test.c. The packets are
# made up, so keep them off the live APRS channels: 144.390 MHz in North America,
# 144.800 in Europe. The frequency is in units of 10 Hz; the screen can change it.
# A PC can open the screen and send from it too: utils/aprs_test.py.
# `make ENABLE_APRS_TX_TEST=1` does it all; to make room, and for a quiet table, it
# leaves out receiving, messages, the automatic beacon, the PC's normal APRS and
# remote control commands, and RS41.
# NEVER SHIP a build with this on.
ENABLE_APRS_TX_TEST             ?= 0
APRS_TX_TEST_FREQUENCY          ?= 14490000
ENABLE_RS41_RELAY               ?= 0
ENABLE_RS41                     ?= 0
ifeq ($(ENABLE_APRS_TX_TEST),1)
    ENABLE_RS41 := 0
    ENABLE_APRS_TX := 1
    ENABLE_APRS_RX := 0
    ENABLE_APRS_MSG := 0
    ENABLE_APRS_TX_PC := 0
    ENABLE_APRS_RX_PC := 0
    ENABLE_UART_RC := 0
endif
ifeq ($(ENABLE_RS41),1)
    ENABLE_RS41_RELAY := 1
ifeq ($(ENABLE_RS41_TX),1)
    ENABLE_RS41_RELAY := 0
    ENABLE_APRS := 0
    ENABLE_FEAT_F4HWN_RESUME_STATE := 0
endif
    ENABLE_AM_FIX := 0
    ENABLE_RSSI_BAR := 0
    ENABLE_UART_RC := 0
    ENABLE_SCAN_RANGES := 0
    ENABLE_FEAT_F4HWN_NARROWER := 0
    ENABLE_COPY_CHAN_TO_VFO := 0
    ENABLE_SQUELCH_MORE_SENSITIVE := 0
    ENABLE_FEAT_F4HWN_CTR := 0
    ENABLE_FLASHLIGHT := 0
    ENABLE_WIDE_RX := 0
    ENABLE_FEAT_F4HWN_CA := 0
    ENABLE_FEAT_F4HWN_INV := 0
    ENABLE_APRS_RX := 0
    ENABLE_APRS_MSG := 0
    ENABLE_BIG_FREQ := 0
endif

# $(call needs,A,B): with A on, B is turned on too, unless the command line has it off
define needs
ifeq ($$($(1)),1)
    $(2) := 1
ifneq ($$($(2)),1)
$$(error $(1)=1 needs $(2)=1)
endif
endif
endef
$(eval $(call needs,ENABLE_RS41_RELAY,ENABLE_APRS_TX))
$(eval $(call needs,ENABLE_APRS_TX_PC,ENABLE_APRS_TX))
$(eval $(call needs,ENABLE_APRS_TX_PC,ENABLE_UART))
$(eval $(call needs,ENABLE_APRS_RX_PC,ENABLE_APRS_RX))
$(eval $(call needs,ENABLE_APRS_RX_PC,ENABLE_UART))
$(eval $(call needs,ENABLE_APRS_MSG,ENABLE_APRS_TX))
$(eval $(call needs,ENABLE_APRS_DIGI,ENABLE_APRS_TX))
$(eval $(call needs,ENABLE_APRS_DIGI,ENABLE_APRS_RX))

# Any of APRS
APRS_ANY := $(if $(filter 1,$(ENABLE_APRS_TX) $(ENABLE_APRS_RX)),1,0)

ifeq ($(ENABLE_AMATEUR_BAND_ONLY),1)
    # The amateur image is 76 bytes short of holding the RdMsg message slot
    # (issue #3) next to AM_FIX, and AM_FIX earns its keep on a radio that can
    # still hear the airband. Resume-state is the cheapest thing worth enough
    # (232 bytes): without it the radio comes up on its configured channel
    # rather than the one it was last left on. All-band keeps it, having the
    # room. Measured 2026-07-27: amateur 61268 (172 free), all-band 61320 (120).
    ENABLE_FEAT_F4HWN_RESUME_STATE := 0
endif

# ---- CONTRIB MODS ----

# Thank you @markusb
ENABLE_REGA                     ?= 0
# Thank you @reppad
ENABLE_EXTRA_UART_CMD           ?= 0
# Radio remote control over UART: key injection, get-state, TX power/bw/mod, display mirror
ENABLE_UART_RC                  ?= 1

# ---- F4HWN MODS ----

ENABLE_FEAT_F4HWN               ?= 1
ENABLE_FEAT_F4HWN_GAME          ?= 0
ENABLE_FEAT_F4HWN_SCREENSHOT    ?= 0
ENABLE_FEAT_F4HWN_SPECTRUM      ?= 1
ENABLE_FEAT_F4HWN_RX_TX_TIMER   ?= 0
ENABLE_FEAT_F4HWN_CHARGING_C    ?= 0
ENABLE_FEAT_F4HWN_SLEEP         ?= 0
ENABLE_FEAT_F4HWN_RESUME_STATE  ?= 1
ENABLE_FEAT_F4HWN_NARROWER      ?= 1
ENABLE_FEAT_F4HWN_INV           ?= 1
ENABLE_FEAT_F4HWN_CTR           ?= 1
ENABLE_FEAT_F4HWN_RESCUE_OPS    ?= 0
ENABLE_FEAT_F4HWN_VOL           ?= 0
ENABLE_FEAT_F4HWN_RESET_CHANNEL ?= 0
ENABLE_FEAT_F4HWN_PMR           ?= 0
ENABLE_FEAT_F4HWN_GMRS_FRS_MURS	?= 0
ENABLE_FEAT_F4HWN_CA            ?= 1
ENABLE_FEAT_F4HWN_DEBUG         ?= 0

# ---- DEBUGGING ----
ENABLE_AM_FIX_SHOW_DATA         ?= 0
ENABLE_AGC_SHOW_DATA            ?= 0
ENABLE_UART_RW_BK_REGS          ?= 0

# ---- COMPILER/LINKER OPTIONS ----
ENABLE_CLANG                    ?= 0
ENABLE_SWD                      ?= 0
ENABLE_OVERLAY                  ?= 0
ENABLE_LTO                      ?= 1
ENABLE_EXPERIMENTAL_CLFAGS      ?= 1

#############################################################

ifeq ($(ENABLE_FEAT_F4HWN),1)
	TARGET = f4hwn
else
	TARGET = firmware
endif

ifeq ($(ENABLE_CLANG),1)
	# GCC's linker, ld, doesn't understand LLVM's generated bytecode
	ENABLE_LTO := 0
endif

ifeq ($(ENABLE_LTO),1)
	# can't have LTO and OVERLAY enabled at same time
	ENABLE_OVERLAY := 0
endif

BSP_DEFINITIONS := $(wildcard hardware/*/*.def)
BSP_HEADERS     := $(patsubst hardware/%,bsp/%,$(BSP_DEFINITIONS))
BSP_HEADERS     := $(patsubst %.def,%.h,$(BSP_HEADERS))

OBJS =
# Startup files
OBJS += start.o
OBJS += init.o
OBJS += syscalls.o
ifeq ($(ENABLE_OVERLAY),1)
	OBJS += sram-overlay.o
endif
OBJS += external/printf/printf.o

# Drivers
OBJS += driver/adc.o
ifeq ($(ENABLE_UART),1)
	OBJS += driver/aes.o
endif
OBJS += driver/backlight.o
ifeq ($(ENABLE_FMRADIO),1)
	OBJS += driver/bk1080.o
endif
OBJS += driver/bk4819.o
ifeq ($(filter $(ENABLE_AIRCOPY) $(ENABLE_UART),1),1)
	OBJS += driver/crc.o
endif
OBJS += driver/eeprom.o
ifeq ($(ENABLE_OVERLAY),1)
	OBJS += driver/flash.o
endif
OBJS += driver/gpio.o
OBJS += driver/i2c.o
OBJS += driver/keyboard.o
OBJS += driver/spi.o
OBJS += driver/st7565.o
OBJS += driver/system.o
OBJS += driver/systick.o
ifeq ($(ENABLE_UART),1)
	OBJS += driver/uart.o
endif

# Main
OBJS += app/action.o
ifeq ($(ENABLE_AIRCOPY),1)
	OBJS += app/aircopy.o
endif
OBJS += app/app.o
OBJS += app/chFrScanner.o
OBJS += app/common.o
OBJS += app/dtmf.o
ifeq ($(ENABLE_REGA),1)
	OBJS += app/rega.o
endif
ifeq ($(ENABLE_FLASHLIGHT),1)
	OBJS += app/flashlight.o
endif
ifeq ($(ENABLE_FMRADIO),1)
	OBJS += app/fm.o
endif
OBJS += app/generic.o
OBJS += app/main.o
OBJS += app/menu.o
ifeq ($(ENABLE_SPECTRUM), 1)
OBJS += app/spectrum.o
endif
ifeq ($(ENABLE_FEAT_F4HWN_SCREENSHOT), 1)
OBJS += screenshot.o
endif
ifeq ($(ENABLE_FEAT_F4HWN_GAME), 1)
OBJS += app/breakout.o
endif
OBJS += app/scanner.o
ifeq ($(ENABLE_UART),1)
	OBJS += app/uart.o
endif
ifeq ($(ENABLE_AM_FIX), 1)
	OBJS += am_fix.o
endif
ifeq ($(APRS_ANY),1)
	OBJS += app/aprs_minimal.o
	OBJS += driver/crc.o
endif
ifeq ($(ENABLE_APRS_TX),1)
	OBJS += app/aprs_tones.o
endif
ifeq ($(ENABLE_APRS_TX_TEST),1)
	OBJS += app/aprs_tx_test.o
endif
ifeq ($(ENABLE_RS41),1)
	OBJS += app/rs41.o
ifeq ($(ENABLE_RS41_MODEM_TEST),1)
	OBJS += app/rs41_modem_test.o
else
	OBJS += app/radiosonde.o
endif
endif
ifeq ($(ENABLE_RS41_LOG),1)
	OBJS += app/rs41_log.o
endif
ifeq ($(ENABLE_RS41_TX)$(ENABLE_RS41_TX_TEST),10)
	OBJS += app/rs41_serial.o
endif
ifeq ($(ENABLE_RS41_QR),1)
	OBJS += app/miniqr.o
endif
OBJS += audio.o
OBJS += bitmaps.o
OBJS += board.o
OBJS += dcs.o
OBJS += font.o
OBJS += frequencies.o
OBJS += functions.o
OBJS += helper/battery.o
OBJS += helper/boot.o
OBJS += misc.o
OBJS += radio.o
OBJS += scheduler.o
OBJS += settings.o
ifeq ($(ENABLE_AIRCOPY),1)
	OBJS += ui/aircopy.o
endif
OBJS += ui/battery.o
ifeq ($(ENABLE_FMRADIO),1)
	OBJS += ui/fmradio.o
endif
OBJS += ui/helper.o
OBJS += ui/inputbox.o
ifeq ($(ENABLE_PWRON_PASSWORD),1)
	OBJS += ui/lock.o
endif
OBJS += ui/main.o
OBJS += ui/menu.o
OBJS += ui/scanner.o
OBJS += ui/status.o
OBJS += ui/ui.o
OBJS += ui/welcome.o
OBJS += version.o
OBJS += main.o

ifeq ($(OS), Windows_NT) # windows
    TOP := $(dir $(realpath $(lastword $(MAKEFILE_LIST))))
    RM = del /Q
    FixPath = $(subst /,\,$1)
    WHERE = where
    NULL_OUTPUT = nul
else # unix
    TOP := $(shell pwd)
    RM = rm -f
    FixPath = $1
    WHERE = which
    NULL_OUTPUT = /dev/null
endif

AS = arm-none-eabi-gcc
LD = arm-none-eabi-gcc

ifeq ($(ENABLE_CLANG),0)
	CC = arm-none-eabi-gcc
# Use GCC's linker to avoid undefined symbol errors
#	LD += arm-none-eabi-gcc
else
#	May need to adjust this to match your system
	CC = clang --sysroot=/usr/arm-none-eabi --target=arm-none-eabi
#	Bloats binaries to 512MB
#	LD = ld.lld
endif

OBJCOPY = arm-none-eabi-objcopy
SIZE = arm-none-eabi-size

ifeq ($(ENABLE_FEAT_F4HWN),1)
	AUTHOR_STRING_1 ?= EGZUMER
	VERSION_STRING_1 ?= v0.22

	AUTHOR_STRING_2 ?= TA1JS
	VERSION_STRING_2 ?= v1.3

	EDITION_STRING ?= APRS

	# Edition branding = the edition maintainer only. The full lineage
	# (Dual Tachyon → OneOfEleven/fagci → egzumer → F4HWN) is credited where
	# it legally must be: the Apache-2.0 LICENSE, per-file copyright headers,
	# and README. Do not fold intermediate-fork handles back into this string.
	AUTHOR_STRING ?= $(AUTHOR_STRING_2)
	VERSION_STRING ?= $(VERSION_STRING_2)

	SQL_TONE ?= 550 # For SA818, use 600 and python3 sa818.py --port /dev/ttyS2 radio --frequency 434.975 --ctcss 71.9 --tail Open
else
	AUTHOR_STRING ?= EGZUMER
	# the user might not have/want git installed
	# can set own version string here (max 7 chars)
	ifneq (, $(shell $(WHERE) git))
		VERSION_STRING ?= $(shell git describe --tags --exact-match 2>$(NULL_OUTPUT))
		ifeq (, $(VERSION_STRING))
            VERSION_STRING := $(shell git rev-parse --short HEAD)
		endif
	endif
	# If there is still no VERSION_STRING we need to make one.
	# It is needed for the firmware packing script
	ifeq (, $(VERSION_STRING))
		VERSION_STRING := NOGIT
	endif
	#VERSION_STRING := 230930b
endif

ASFLAGS = -c -mcpu=cortex-m0
ifeq ($(ENABLE_OVERLAY),1)
	ASFLAGS += -DENABLE_OVERLAY
endif

CFLAGS =
ifeq ($(ENABLE_CLANG),0)
	CFLAGS += -Os -Wall -Werror -mcpu=cortex-m0 -fshort-enums -fno-delete-null-pointer-checks -std=c2x -MMD
	#CFLAGS += -Os -Wall -Werror -mcpu=cortex-m0 -fno-builtin -fshort-enums -fno-delete-null-pointer-checks -std=c2x -MMD
	#CFLAGS += -Os -Wall -Werror -mcpu=cortex-m0 -fno-builtin -fshort-enums -fno-delete-null-pointer-checks -std=c11 -MMD
	#CFLAGS += -Os -Wall -Werror -mcpu=cortex-m0 -fno-builtin -fshort-enums -fno-delete-null-pointer-checks -std=c99 -MMD
	#CFLAGS += -Os -Wall -Werror -mcpu=cortex-m0 -fno-builtin -fshort-enums -fno-delete-null-pointer-checks -std=gnu99 -MMD
	#CFLAGS += -Os -Wall -Werror -mcpu=cortex-m0 -fno-builtin -fshort-enums -fno-delete-null-pointer-checks -std=gnu11 -MMD
else
	# Oz needed to make it fit on flash
	CFLAGS += -Oz -Wall -Werror -mcpu=cortex-m0 -fno-builtin -fshort-enums -fno-delete-null-pointer-checks -std=c2x -MMD
endif

ifeq ($(ENABLE_EXPERIMENTAL_CLFAGS),1)
	CFLAGS += -funroll-loops -ffat-lto-objects
endif

ifeq ($(ENABLE_LTO),1)
	CFLAGS += -flto=auto
else
	# We get most of the space savings if LTO creates problems
	CFLAGS += -ffunction-sections -fdata-sections
endif

# May cause unhelpful build failures
#CFLAGS += -Wpadded

# catch any and all warnings
CFLAGS += -Wextra
#CFLAGS += -Wpedantic

CFLAGS += -DPRINTF_INCLUDE_CONFIG_H
CFLAGS += -DAUTHOR_STRING=\"$(AUTHOR_STRING)\" -DVERSION_STRING=\"$(VERSION_STRING)\"

ifeq ($(ENABLE_SPECTRUM),1)
CFLAGS += -DENABLE_SPECTRUM
endif
ifeq ($(ENABLE_SWD),1)
	CFLAGS += -DENABLE_SWD
endif
ifeq ($(ENABLE_OVERLAY),1)
	CFLAGS += -DENABLE_OVERLAY
endif
ifeq ($(ENABLE_AIRCOPY),1)
	CFLAGS += -DENABLE_AIRCOPY
endif
ifeq ($(ENABLE_FMRADIO),1)
	CFLAGS += -DENABLE_FMRADIO
endif
ifeq ($(ENABLE_UART),1)
	CFLAGS += -DENABLE_UART
endif
ifeq ($(ENABLE_BIG_FREQ),1)
	CFLAGS  += -DENABLE_BIG_FREQ
endif
ifeq ($(ENABLE_SMALL_BOLD),1)
	CFLAGS  += -DENABLE_SMALL_BOLD
endif
ifeq ($(ENABLE_NOAA),1)
	CFLAGS  += -DENABLE_NOAA
endif
ifeq ($(ENABLE_VOICE),1)
	CFLAGS  += -DENABLE_VOICE
endif
ifeq ($(ENABLE_VOX),1)
	CFLAGS  += -DENABLE_VOX
endif
ifeq ($(ENABLE_ALARM),1)
	CFLAGS  += -DENABLE_ALARM
endif
ifeq ($(ENABLE_TX1750),1)
	CFLAGS  += -DENABLE_TX1750
endif
ifeq ($(ENABLE_PWRON_PASSWORD),1)
	CFLAGS  += -DENABLE_PWRON_PASSWORD
endif
ifeq ($(ENABLE_KEEP_MEM_NAME),1)
	CFLAGS  += -DENABLE_KEEP_MEM_NAME
endif
ifeq ($(ENABLE_WIDE_RX),1)
	CFLAGS  += -DENABLE_WIDE_RX
endif
ifeq ($(ENABLE_AMATEUR_BAND_ONLY),1)
	CFLAGS  += -DENABLE_AMATEUR_BAND_ONLY
endif
ifeq ($(ENABLE_TX_WHEN_AM),1)
	CFLAGS  += -DENABLE_TX_WHEN_AM
endif
ifeq ($(ENABLE_F_CAL_MENU),1)
	CFLAGS  += -DENABLE_F_CAL_MENU
endif
ifeq ($(ENABLE_CTCSS_TAIL_PHASE_SHIFT),1)
	CFLAGS  += -DENABLE_CTCSS_TAIL_PHASE_SHIFT
endif
ifeq ($(ENABLE_BOOT_BEEPS),1)
	CFLAGS  += -DENABLE_BOOT_BEEPS
endif
ifeq ($(ENABLE_SHOW_CHARGE_LEVEL),1)
	CFLAGS  += -DENABLE_SHOW_CHARGE_LEVEL
endif
ifeq ($(ENABLE_REVERSE_BAT_SYMBOL),1)
	CFLAGS  += -DENABLE_REVERSE_BAT_SYMBOL
endif
ifeq ($(ENABLE_NO_CODE_SCAN_TIMEOUT),1)
	CFLAGS  += -DENABLE_NO_CODE_SCAN_TIMEOUT
endif
ifeq ($(ENABLE_AM_FIX),1)
	CFLAGS  += -DENABLE_AM_FIX
endif
ifeq ($(APRS_ANY),1)
	CFLAGS  += -DENABLE_APRS
endif
ifeq ($(ENABLE_APRS_TX),1)
	CFLAGS  += -DENABLE_APRS_TX
endif
ifeq ($(ENABLE_APRS_TX_PC),1)
	CFLAGS  += -DENABLE_APRS_TX_PC
endif
ifeq ($(ENABLE_APRS_RX_PC),1)
	CFLAGS  += -DENABLE_APRS_RX_PC
endif
ifeq ($(ENABLE_APRS_RX),1)
	CFLAGS  += -DENABLE_APRS_RX
endif
ifeq ($(ENABLE_APRS_MSG),1)
	CFLAGS  += -DENABLE_APRS_MSG
endif
ifeq ($(ENABLE_APRS_DIGI),1)
	CFLAGS  += -DENABLE_APRS_DIGI
endif
ifeq ($(ENABLE_MIC_PROBE),1)
	CFLAGS  += -DENABLE_MIC_PROBE
endif
ifeq ($(ENABLE_APRS_ACOUSTIC),1)
	CFLAGS  += -DENABLE_APRS_ACOUSTIC
endif
ifneq ($(APRS_BENCH_POWER),0)
ifeq ($(filter $(APRS_BENCH_POWER),3 4 5 6 7),)
$(error APRS_BENCH_POWER is 0 or 3 to 7)
endif
	CFLAGS  += -DAPRS_BENCH_POWER=$(APRS_BENCH_POWER)u
endif
ifeq ($(ENABLE_APRS_TX_TEST),1)
	CFLAGS  += -DENABLE_APRS_TX_TEST -DAPRS_TX_TEST_FREQUENCY=$(APRS_TX_TEST_FREQUENCY)u
endif
ifeq ($(ENABLE_RS41),1)
	CFLAGS  += -DENABLE_RS41
endif
ifeq ($(ENABLE_RS41_REPAIR),1)
	CFLAGS  += -DENABLE_RS41_REPAIR
endif
ifeq ($(ENABLE_RS41_LOG),1)
	CFLAGS  += -DENABLE_RS41_LOG
endif
ifeq ($(ENABLE_RS41_MODEM_TEST),1)
	CFLAGS  += -DENABLE_RS41_MODEM_TEST
endif
ifeq ($(ENABLE_RS41_RELAY),1)
	CFLAGS  += -DENABLE_RS41_RELAY
endif
ifeq ($(ENABLE_RS41_RELAY_TEST),1)
	CFLAGS  += -DENABLE_RS41_RELAY_TEST -DRS41_RELAY_TEST_WAIT=$(RS41_RELAY_TEST_WAIT)u
endif
ifeq ($(ENABLE_RS41_TX),1)
	CFLAGS  += -DENABLE_RS41_TX -DRS41_TX_LAT=$(RS41_TX_LAT) -DRS41_TX_LON=$(RS41_TX_LON) -DRS41_TX_ALT=$(RS41_TX_ALT) -DRS41_TX_POWER=$(RS41_TX_POWER)
endif
ifeq ($(ENABLE_RS41_TX)$(ENABLE_RS41_TX_TEST),10)
	CFLAGS  += -DENABLE_RS41_TX_SERIAL -DRS41_TX_ID=\"$(RS41_TX_ID)\"
endif
ifeq ($(ENABLE_RS41_TX_TEST),1)
	CFLAGS  += -DENABLE_RS41_TX_TEST -DRS41_TX_TEST_FREQUENCY=$(RS41_TX_TEST_FREQUENCY) -DRS41_TX_TEST_ONLY=$(RS41_TX_TEST_ONLY)
endif
ifeq ($(ENABLE_RS41_QR),1)
	CFLAGS  += -DENABLE_RS41_QR
endif
ifeq ($(ENABLE_AM_FIX_SHOW_DATA),1)
	CFLAGS  += -DENABLE_AM_FIX_SHOW_DATA
endif
ifeq ($(ENABLE_SQUELCH_MORE_SENSITIVE),1)
	CFLAGS  += -DENABLE_SQUELCH_MORE_SENSITIVE
endif
ifeq ($(ENABLE_FASTER_CHANNEL_SCAN),1)
	CFLAGS  += -DENABLE_FASTER_CHANNEL_SCAN
endif
ifeq ($(ENABLE_BACKLIGHT_ON_RX),1)
	CFLAGS  += -DENABLE_BACKLIGHT_ON_RX
endif
ifeq ($(ENABLE_RSSI_BAR),1)
	CFLAGS  += -DENABLE_RSSI_BAR
endif
ifeq ($(ENABLE_AUDIO_BAR),1)
	CFLAGS  += -DENABLE_AUDIO_BAR
endif
ifeq ($(ENABLE_COPY_CHAN_TO_VFO),1)
	CFLAGS  += -DENABLE_COPY_CHAN_TO_VFO
endif
ifeq ($(ENABLE_SINGLE_VFO_CHAN),1)
	CFLAGS  += -DENABLE_SINGLE_VFO_CHAN
endif
ifeq ($(ENABLE_BAND_SCOPE),1)
	CFLAGS += -DENABLE_BAND_SCOPE
endif
ifeq ($(ENABLE_REDUCE_LOW_MID_TX_POWER),1)
	CFLAGS  += -DENABLE_REDUCE_LOW_MID_TX_POWER
endif
ifeq ($(ENABLE_BYP_RAW_DEMODULATORS),1)
	CFLAGS  += -DENABLE_BYP_RAW_DEMODULATORS
endif
ifeq ($(ENABLE_BLMIN_TMP_OFF),1)
	CFLAGS  += -DENABLE_BLMIN_TMP_OFF
endif
ifeq ($(ENABLE_SCAN_RANGES),1)
	CFLAGS  += -DENABLE_SCAN_RANGES
endif
ifeq ($(ENABLE_DTMF_CALLING),1)
	CFLAGS  += -DENABLE_DTMF_CALLING
endif
ifeq ($(ENABLE_REGA),1)
	CFLAGS  += -DENABLE_REGA
endif
ifeq ($(ENABLE_AGC_SHOW_DATA),1)
	CFLAGS  += -DENABLE_AGC_SHOW_DATA
endif
ifeq ($(ENABLE_FLASHLIGHT),1)
	CFLAGS  += -DENABLE_FLASHLIGHT
endif
ifeq ($(ENABLE_UART_RW_BK_REGS),1)
	CFLAGS  += -DENABLE_UART_RW_BK_REGS
endif
ifeq ($(ENABLE_UART_RC),1)
	CFLAGS  += -DENABLE_UART_RC
endif
ifeq ($(ENABLE_CUSTOM_MENU_LAYOUT),1)
	CFLAGS  += -DENABLE_CUSTOM_MENU_LAYOUT
endif
ifeq ($(ENABLE_FEAT_F4HWN),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN
	CFLAGS  += -DALERT_TOT=10
	CFLAGS  += -DSQL_TONE=$(SQL_TONE)
	CFLAGS  += -DAUTHOR_STRING_1=\"$(AUTHOR_STRING_1)\" -DVERSION_STRING_1=\"$(VERSION_STRING_1)\"
	CFLAGS  += -DAUTHOR_STRING_2=\"$(AUTHOR_STRING_2)\" -DVERSION_STRING_2=\"$(VERSION_STRING_2)\"
	CFLAGS  += -DEDITION_STRING=\"$(EDITION_STRING)\"
else
	CFLAGS  += -DSQL_TONE=550
endif
ifeq ($(ENABLE_FEAT_F4HWN_GAME),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_GAME
endif
ifeq ($(ENABLE_FEAT_F4HWN_SCREENSHOT),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_SCREENSHOT
endif
ifeq ($(ENABLE_FEAT_F4HWN_SPECTRUM),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_SPECTRUM
endif
ifeq ($(ENABLE_FEAT_F4HWN_RX_TX_TIMER),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_RX_TX_TIMER
endif
ifeq ($(ENABLE_FEAT_F4HWN_CHARGING_C),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_CHARGING_C
endif
ifeq ($(ENABLE_FEAT_F4HWN_SLEEP),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_SLEEP
endif
ifeq ($(ENABLE_FEAT_F4HWN_RESUME_STATE),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_RESUME_STATE
endif
ifeq ($(ENABLE_FEAT_F4HWN_NARROWER),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_NARROWER
endif
ifeq ($(ENABLE_FEAT_F4HWN_INV),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_INV
endif
ifeq ($(ENABLE_FEAT_F4HWN_CTR),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_CTR
endif
ifneq ($(filter $(ENABLE_FEAT_F4HWN_RESCUE_OPS),1 2),)
	CFLAGS  += -DENABLE_FEAT_F4HWN_RESCUE_OPS=$(ENABLE_FEAT_F4HWN_RESCUE_OPS)
endif
ifeq ($(ENABLE_FEAT_F4HWN_VOL),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_VOL
endif
ifeq ($(ENABLE_FEAT_F4HWN_RESET_CHANNEL),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_RESET_CHANNEL
endif
ifeq ($(ENABLE_FEAT_F4HWN_PMR),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_PMR
endif
ifeq ($(ENABLE_FEAT_F4HWN_GMRS_FRS_MURS),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_GMRS_FRS_MURS
endif
ifeq ($(ENABLE_FEAT_F4HWN_CA),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_CA
endif
ifeq ($(ENABLE_FEAT_F4HWN_DEBUG),1)
	CFLAGS  += -DENABLE_FEAT_F4HWN_DEBUG
endif
ifeq ($(ENABLE_EXTRA_UART_CMD),1)
	CFLAGS  += -DENABLE_EXTRA_UART_CMD
endif

LDFLAGS =
LDFLAGS += -z noexecstack -mcpu=cortex-m0 -nostartfiles -Wl,-T,firmware.ld -Wl,--gc-sections
LDFLAGS += -Wl,-u,_sbrk

# Use newlib-nano instead of newlib
LDFLAGS += --specs=nano.specs

ifeq ($(DEBUG),1)
	ASFLAGS += -g
	CFLAGS  += -g
	LDFLAGS += -g
endif

INC =
INC += -I $(TOP)
INC += -I $(TOP)/external/CMSIS_5/CMSIS/Core/Include/
INC += -I $(TOP)/external/CMSIS_5/Device/ARM/ARMCM0/Include

LIBS =

DEPS = $(OBJS:.o=.d)



ifneq (, $(shell $(WHERE) python))
    MY_PYTHON := python
else ifneq (, $(shell $(WHERE) python3))
    MY_PYTHON := python3
endif

ifdef MY_PYTHON
    HAS_CRCMOD := $(shell $(MY_PYTHON) -c "import crcmod" 2>&1)
endif

all: $(TARGET)
	$(OBJCOPY) -O binary $< $<.bin

ifndef MY_PYTHON
	$(info )
	$(info !!!!!!!! PYTHON NOT FOUND, *.PACKED.BIN WON'T BE BUILT)
	$(info )
else ifneq (,$(HAS_CRCMOD))
	$(info )
	$(info !!!!!!!! CRCMOD NOT INSTALLED, *.PACKED.BIN WON'T BE BUILT)
	$(info !!!!!!!! run: pip install crcmod)
	$(info )
else
ifeq ($(ENABLE_FEAT_F4HWN),1)
	-$(MY_PYTHON) fw-pack.py $<.bin $(AUTHOR_STRING_2) $(VERSION_STRING_2) $<.packed.bin
else
	-$(MY_PYTHON) fw-pack.py $<.bin $(AUTHOR_STRING) $(VERSION_STRING) $<.packed.bin
endif
endif

	$(SIZE) $<

debug:
	/opt/openocd/bin/openocd -c "bindto 0.0.0.0" -f interface/jlink.cfg -f dp32g030.cfg

flash:
	/opt/openocd/bin/openocd -c "bindto 0.0.0.0" -f interface/jlink.cfg -f dp32g030.cfg -c "write_image firmware.bin 0; shutdown;"

version.o: .FORCE

$(TARGET): $(OBJS)
	$(LD) $(LDFLAGS) $^ -o $@ $(LIBS)

bsp/dp32g030/%.h: hardware/dp32g030/%.def

%.o: %.c | $(BSP_HEADERS)
	$(CC) $(CFLAGS) $(INC) -c $< -o $@

%.o: %.S
	$(AS) $(ASFLAGS) $< -o $@

.FORCE:

-include $(DEPS)

# The RS41 and APRS test objects are only in OBJS when their flags are on, so a
# plain `make clean` would leave them behind, built with the old flags.
RS41_OBJS = app/rs41.o app/radiosonde.o app/rs41_log.o app/rs41_modem_test.o app/miniqr.o
RS41_OBJS += app/aprs_tx_test.o app/rs41_serial.o

# What a command line gives: make features ENABLE_RS41=1 ...
FEATURES = APRS_TX APRS_RX APRS_TX_PC APRS_RX_PC
.PHONY: features
features:
	@$(foreach f,$(FEATURES),echo "ENABLE_$(f) = $(ENABLE_$(f))";)

clean:
	$(RM) $(call FixPath, $(TARGET).bin $(TARGET).packed.bin $(TARGET) $(OBJS) $(DEPS) $(RS41_OBJS) $(RS41_OBJS:.o=.d))

doxygen:
	doxygen
