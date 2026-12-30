/* RS41 reception through the BK4819's own FSK modem - bench test.
 *
 * The manual only documents that modem up to 2400 baud, and RS41 is 4800. This
 * build answered whether it works anyway, and found the settings the Sonde app
 * (radiosonde.c) now uses.
 *
 * It replaces the Sonde app (F + 9) when built with ENABLE_RS41_MODEM_TEST=1,
 * receives only, and writes nothing to the EEPROM. Everything it sees also goes
 * out on the programming cable (rs41_log.h, utils/rs41_log.py).
 *
 * It does (2026-12-29): with REG_58 bandwidth 4 and gain 3, and the modem's
 * clock at 4920 baud. At 4800 it drops 10 to 20 bits a frame, at 4920 up to 9;
 * RS41_DecodeSlipped() copes with that.
 *
 * What is left: it caught 12 of 12 frames that had 100 ms of plain carrier
 * first, but 4 of 16 that began right after the key-up, and those late in the
 * preamble. Something takes some 75 ms to settle. This tries what that may be:
 * the gain control, the DC filter, or being off frequency.
 *
 * It moves on after each burst (BURST_MIN frames or more, then BURST_GAP_MS of
 * silence), so that every setting gets the same mix of frames.
 * Key 8 shows the results table and sends it on the cable (TABLE, ROW, END).
 */

#include <string.h>

#include "app/radiosonde.h"
#include "app/rs41.h"
#include "app/rs41_log.h"
#include "ARMCM0.h"
#include "audio.h"
#include "bsp/dp32g030/gpio.h"
#include "driver/backlight.h"
#include "driver/bk4819.h"
#include "driver/bk4819-regs.h"
#include "driver/gpio.h"
#include "driver/keyboard.h"
#include "driver/st7565.h"
#include "driver/system.h"
#include "external/printf/printf.h"
#include "misc.h"
#include "radio.h"
#include "ui/helper.h"
#include "ui/ui.h"

#define FREQ_MIN      40000000u
#define FREQ_MAX      40600000u
#define FREQ_DEFAULT  40250000u
#define FREQ_STEP     10000u     // 100 kHz

#define TICKS_PER_MS  48000u
#define SIGNAL_DBM    (-100)     // noise is about -115
#define FRAME_GAP_MS  700u       // silence that parts two frames; they come every 1 to 2.1 s
#define BURST_GAP_MS  4000u      // silence that ends a burst
#define BURST_MIN     5u         // frames; a shorter burst doesn't move it on
#define STALL_MS      60u        // no data for this long: the modem gave up

#define RATE          4920u      // the best of 4800 to 5060
#define N_CONFIGS     8u
#define NO_HEADER     64u
// Bytes captured after the sync, in whole 4-word FIFO reads: the rest of the
// preamble (up to 38) and the frame (320).
#define CAPTURE_BYTES 360u

#define IRQ_MASK      (BK4819_REG_02_FSK_RX_SYNC | BK4819_REG_02_FSK_FIFO_ALMOST_FULL | \
                       BK4819_REG_02_FSK_RX_FINISHED)

typedef struct {
    uint8_t heard;     // times a signal came up: frames sent
    uint8_t syncs;
    uint8_t min_err;
    uint8_t ok;        // captures with a good STATUS block
    uint8_t pos;       // and with a good position
} Result_t;

// The likeliest first. What the filter's numbers mean isn't documented, only
// that 0 is none; the chip's own is 6.
#define GAIN_AUTO     7u
static const struct {
    uint8_t gain;      // GAIN_AUTO, or held at this row of the gain table (3 is the most)
    uint8_t dc;        // REG_7E<2:0>, receive DC filter
    int8_t  offset;    // of the frequency, 10 Hz
} kConfigs[N_CONFIGS] = {
    {GAIN_AUTO, 6, 0}, {3, 6, 0}, {GAIN_AUTO, 2, 0}, {GAIN_AUTO, 0, 0},
    {GAIN_AUTO, 4, 0}, {GAIN_AUTO, 7, 0}, {2, 6, 0}, {GAIN_AUTO, 6, 50},
};

static RS41_Decoder_t gDec;
static uint8_t        gCapture[CAPTURE_BYTES];
static Result_t       gResults[N_CONFIGS];

static uint32_t gFreq;
static uint8_t  gConfig;
static uint8_t  gBurst;          // frames heard in this burst
static bool     gHold;
static bool     gTable;
static bool     gAudio;

static uint16_t gFramesRx, gFramesOk;
static uint16_t gLastBytes;      // size of the last capture
static uint16_t gLastBaud;       // its measured bit rate
static uint8_t  gLastErr;
static RS41_Slip_t gLastSlip;
static uint8_t  gCrcSeen;        // every block CRC that ever passed
static char     gSondeId[10];
static int32_t  gLat, gLon;
static int16_t  gRssiNow, gRssiPeak;

// ---------------------------------------------------------------------------
// Time, from the free-running SysTick. Call at least every 10 ms.
// ---------------------------------------------------------------------------

static uint32_t gTickLast;

static uint32_t Ticks(void)
{
    const uint32_t now     = SysTick->VAL;
    const uint32_t elapsed = (gTickLast >= now) ? gTickLast - now : gTickLast + SysTick->LOAD + 1u - now;
    gTickLast = now;
    return elapsed;
}

// ---------------------------------------------------------------------------
// Modem
// ---------------------------------------------------------------------------

// "AUTO DC6 +0HZ"
static void ConfigName(uint8_t c, char *s)
{
    char gain[8];
    if (kConfigs[c].gain == GAIN_AUTO)
        strcpy(gain, "AUTO");
    else
        sprintf(gain, "FIX%u", kConfigs[c].gain);
    sprintf(s, "%s DC%u +%dHZ", gain, kConfigs[c].dc, kConfigs[c].offset * 10);
}

static void Modem_Arm(void)
{
    BK4819_WriteRegister(BK4819_REG_59, 0x4000);  // clear RX FIFO
    BK4819_WriteRegister(BK4819_REG_02, 0);
    BK4819_WriteRegister(BK4819_REG_59, 0x1000);  // FSK RX on, no scrambler
}

static void Modem_Setup(void)
{
    BK4819_WriteRegister(BK4819_REG_3F, 0);
    BK4819_WriteRegister(BK4819_REG_59, 0);
    BK4819_SetFrequency(gFreq + kConfigs[gConfig].offset);
    BK4819_PickRXFilterPathBasedOnFrequency(gFreq);  // UHF, whatever the main screen was on
    BK4819_WriteRegister(BK4819_REG_30, 0);
    BK4819_RX_TurnOn();

    // The same receiver settings as the Sonde app: wide, AF filters off.
    BK4819_WriteRegister(BK4819_REG_43,
        (7u << 12) | (7u << 9) | (4u << 6) | (2u << 4) | (1u << 3));
    BK4819_WriteRegister(BK4819_REG_2B,
        BK4819_ReadRegister(BK4819_REG_2B) | (1u << 10) | (1u << 9) | (1u << 8));
    BK4819_WriteRegister(BK4819_REG_4D, 0);       // squelch open
    BK4819_WriteRegister(BK4819_REG_4E, 0x206F);
    BK4819_InitAGC(false);
    BK4819_SetAGC(true);
    BK4819_ToggleGpioOut(BK4819_GPIO0_PIN28_RX_ENABLE, true);
    BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, false);
    BK4819_SetAF(BK4819_AF_FM);
    const uint16_t r73 = BK4819_ReadRegister((BK4819_REGISTER_t)0x73);  // <4> AFC off
    BK4819_WriteRegister((BK4819_REGISTER_t)0x73, r73 | (1u << 4));

    const bool fixed = kConfigs[gConfig].gain != GAIN_AUTO;
    BK4819_WriteRegister(BK4819_REG_7E,
        (BK4819_ReadRegister(BK4819_REG_7E) & ~((1u << 15) | (7u << 12) | 7u)) |
        (fixed ? (1u << 15) : 0u) |                                    // <15> hold the gain
        ((fixed ? kConfigs[gConfig].gain : 3u) << 12) |                // <14:12> at this row
        kConfigs[gConfig].dc);                                         // <2:0> receive DC filter

    BK4819_WriteRegister(BK4819_REG_70, (1u << 7) | 96u);
    // Bit clock = baud * 10.32444. 4800 gives 49557, which still fits.
    BK4819_WriteRegister(BK4819_REG_72, (uint16_t)((RATE * 103244u + 5000u) / 10000u));
    BK4819_WriteRegister(BK4819_REG_58,
        (0u << 10) |                              // RX mode: plain FSK
        (3u << 8) |                               // RX gain
        (3u << 6) |                               // FSK enable
        (4u << 1) |                               // RX bandwidth for 2400 baud
        (1u << 0));                               // FSK enable
    // The modem looks for the sync in both polarities.
    BK4819_WriteRegister(BK4819_REG_5A, 0xAAAA);
    BK4819_WriteRegister(BK4819_REG_5B, 0xAAAA);
    BK4819_WriteRegister(BK4819_REG_5C, 0xAA30);  // modem's own CRC off

    const uint16_t len = CAPTURE_BYTES - 1u;
    BK4819_WriteRegister(BK4819_REG_5D, (uint16_t)((len & 0xFFu) << 8) | (uint16_t)((len >> 8) << 5));
    BK4819_WriteRegister(BK4819_REG_5E, (64u << 3) | 4u);  // RX FIFO "almost full" at 4 words of 8
    BK4819_WriteRegister(BK4819_REG_3F, IRQ_MASK);

    Modem_Arm();

    // Read back, to see what the chip really accepted.
    char name[24];
    ConfigName(gConfig, name);
    RS41_Log("CFG %u khz=%lu %s r7E=%04X r58=%04X r72=%04X r59=%04X r5A=%04X r5B=%04X",
             gConfig + 1u, (unsigned long)gFreq / 100u, name, BK4819_ReadRegister(BK4819_REG_7E),
             BK4819_ReadRegister(BK4819_REG_58), BK4819_ReadRegister(BK4819_REG_72),
             BK4819_ReadRegister(BK4819_REG_59), BK4819_ReadRegister(BK4819_REG_5A),
             BK4819_ReadRegister(BK4819_REG_5B));
    RS41_Log("REG r5C=%04X r5D=%04X r5E=%04X r3F=%04X r70=%04X r30=%04X r43=%04X r2B=%04X r73=%04X r48=%04X",
             BK4819_ReadRegister(BK4819_REG_5C), BK4819_ReadRegister(BK4819_REG_5D),
             BK4819_ReadRegister(BK4819_REG_5E), BK4819_ReadRegister(BK4819_REG_3F),
             BK4819_ReadRegister(BK4819_REG_70), BK4819_ReadRegister(BK4819_REG_30),
             BK4819_ReadRegister(BK4819_REG_43), BK4819_ReadRegister(BK4819_REG_2B),
             BK4819_ReadRegister((BK4819_REGISTER_t)0x73), BK4819_ReadRegister(BK4819_REG_48));
    // Don't let the time spent logging eat the start of a frame already coming.
    Modem_Arm();
}

static uint16_t Modem_Interrupts(void)
{
    if (!(BK4819_ReadRegister(BK4819_REG_0C) & 1u))
        return 0;
    BK4819_WriteRegister(BK4819_REG_02, 0);
    return BK4819_ReadRegister(BK4819_REG_02);
}

// Read one capture into gCapture. `flags` are the interrupts already fetched.
static void Modem_Capture(uint16_t flags)
{
    const uint16_t want  = CAPTURE_BYTES;
    uint16_t       count = 0;
    uint32_t       quiet = 0;      // since the last data
    uint32_t       span  = 0;      // from the first FIFO read to the last
    uint32_t       since = 0;

    Ticks();
    while (count < want) {
        uint8_t words = 0;
        if (flags & BK4819_REG_02_FSK_FIFO_ALMOST_FULL)
            words = 4;
        if (flags & BK4819_REG_02_FSK_RX_FINISHED)
            words = 8;

        if (words) {
            if (count > 0)
                span += since;
            since = 0;
            quiet = 0;
            while (words-- && count < want) {
                const uint16_t w = BK4819_ReadRegister(BK4819_REG_5F);
                gCapture[count++] = (uint8_t)w;
                gCapture[count++] = (uint8_t)(w >> 8);
            }
        }
        if (flags & BK4819_REG_02_FSK_RX_FINISHED)
            break;

        const uint32_t t = Ticks();
        since += t;
        quiet += t;
        if (quiet > STALL_MS * TICKS_PER_MS)
            break;
        flags = Modem_Interrupts();
    }

    gLastBytes = count;
    // Too short a stretch says nothing about the rate.
    gLastBaud = (count >= 40u && span >= 1000u) ? (uint16_t)((count - 8u) * 8u * TICKS_PER_MS / (span / 1000u)) : 0u;
}

// ---------------------------------------------------------------------------
// Decoding a capture
// ---------------------------------------------------------------------------

static void Capture_Decode(void)
{
    Result_t *r = &gResults[gConfig];

    const bool any = RS41_DecodeSlipped(&gDec, gCapture, gLastBytes * 8u, &gLastSlip);

    gLastErr = gLastSlip.header_errors;
    if (gLastErr < r->min_err)
        r->min_err = gLastErr;
    if (gLastErr <= 4u)
        gFramesRx++;
    gCrcSeen |= gDec.data.crc_ok;
    if (!any)
        return;

    gFramesOk++;
    if ((gDec.data.crc_ok & RS41_CRC_STATUS) && r->ok < 99) {
        r->ok++;
        memcpy(gSondeId, gDec.data.sonde_id, sizeof(gSondeId));
        gSondeId[8] = 0;
    }
    if ((gDec.data.crc_ok & RS41_CRC_GPS3) && r->pos < 99) {
        r->pos++;
        gLat = gDec.data.lat_1e6;
        gLon = gDec.data.lon_1e6;
    }
    RS41_LogFrame(&gDec.data);
}

// ---------------------------------------------------------------------------
// Screens
// ---------------------------------------------------------------------------

static void Results_Clear(void)
{
    for (uint8_t i = 0; i < N_CONFIGS; i++)
        gResults[i] = (Result_t){.min_err = NO_HEADER};
    gFramesRx = gFramesOk = 0;
    gCrcSeen = 0;
    gLastBytes = gLastBaud = 0;
    gLastErr = NO_HEADER;
    gSondeId[0] = 0;
    gRssiPeak = -160;
    gBurst = 0;
}

// The table on the serial cable, so it needn't be read off the screen: a line
// for the totals and one per setting. Takes about a fifth of a second.
static void Results_Log(void)
{
    RS41_Log("TABLE khz=%lu cfg=%u rx=%u ok=%u crc=%02X", (unsigned long)gFreq / 100u, gConfig + 1u,
             gFramesRx, gFramesOk, gCrcSeen);
    for (uint8_t i = 0; i < N_CONFIGS; i++) {
        const Result_t *r = &gResults[i];
        char name[24];
        ConfigName(i, name);
        RS41_Log("ROW cfg=%u %s heard=%u syncs=%u id=%u pos=%u min_err=%u", i + 1u, name,
                 r->heard, r->syncs, r->ok, r->pos, r->min_err);
    }
    RS41_Log("END");
}

static uint8_t Results_Best(void)
{
    uint8_t best = 0;
    for (uint8_t i = 1; i < N_CONFIGS; i++) {
        const Result_t *a = &gResults[i], *b = &gResults[best];
        if (a->ok + a->pos > b->ok + b->pos || (a->ok + a->pos == b->ok + b->pos && a->min_err < b->min_err))
            best = i;
    }
    return best;
}

static void Line(uint8_t n, const char *s) { GUI_DisplaySmallest(s, 0, n * 8u, false, true); }

static void DrawLive(void)
{
    char s[40];

    sprintf(s, "%u/%u ", gConfig + 1u, N_CONFIGS);
    ConfigName(gConfig, s + strlen(s));
    Line(0, s);

    sprintf(s, "RSSI %d PEAK %d DBM", gRssiNow, gRssiPeak);
    Line(1, s);

    sprintf(s, "HEARD %u SYNC %u BAUD %u", gResults[gConfig].heard, gResults[gConfig].syncs, gLastBaud);
    Line(2, s);

    sprintf(s, "HDR ERR %u LOST %d %d CRC %02X", gLastErr, -gLastSlip.status, -gLastSlip.position, gCrcSeen);
    Line(3, s);

    sprintf(s, "RX %u OK %u %s", gFramesRx, gFramesOk, gSondeId);
    Line(4, s);

    const uint8_t b = Results_Best();
    sprintf(s, "BEST %02u ID %u POS %u", b + 1u, gResults[b].ok, gResults[b].pos);
    Line(5, s);

    sprintf(s, "%d.%04d %d.%04d", (int)(gLat / 1000000), (int)((gLat < 0 ? -gLat : gLat) % 1000000 / 100),
            (int)(gLon / 1000000), (int)((gLon < 0 ? -gLon : gLon) % 1000000 / 100));
    Line(6, s);
}

// A row per setting: frames heard, syncs, IDs, positions.
static void DrawTable(void)
{
    char s[40];

    for (uint8_t i = 0; i < N_CONFIGS; i++) {
        const Result_t *r = &gResults[i];
        ConfigName(i, s);
        GUI_DisplaySmallest(s, 0, i * 7u, false, true);
        sprintf(s, "%2u %2u %2u %2u", r->heard, r->syncs, r->ok, r->pos);
        GUI_DisplaySmallest(s, 72, i * 7u, false, true);
    }
}

static void Render(void)
{
    char s[40];

    UI_DisplayClear();
    memset(gStatusLine, 0, sizeof(gStatusLine));

    if (gTable)
        strcpy(s, "SETTING      HEARD SYNC ID POS");
    else
        sprintf(s, "MODEM %u.%03u %s", (unsigned)(gFreq / 100000u), (unsigned)(gFreq % 100000u / 100u),
                gHold ? "HOLD" : "AUTO");
    GUI_DisplaySmallest(s, 0, 1, true, true);

    if (gTable)
        DrawTable();
    else
        DrawLive();

    ST7565_BlitStatusLine();
    ST7565_BlitFullScreen();
}

// ---------------------------------------------------------------------------
// Keys. Returns false on EXIT; sets *restart if the modem must be set up again.
// ---------------------------------------------------------------------------

static bool HandleKey(KEY_Code_t key, bool *restart)
{
    switch (key) {
        case KEY_EXIT:
            return false;
        case KEY_UP:
            gFreq = (gFreq + FREQ_STEP > FREQ_MAX) ? FREQ_MIN : gFreq + FREQ_STEP;
            Results_Clear();
            break;
        case KEY_DOWN:
            gFreq = (gFreq < FREQ_MIN + FREQ_STEP) ? FREQ_MAX : gFreq - FREQ_STEP;
            Results_Clear();
            break;
        case KEY_SIDE1:
            gHold   = true;
            gConfig = (gConfig + 1u) % N_CONFIGS;
            break;
        case KEY_SIDE2:
            gHold   = true;
            gConfig = (gConfig + N_CONFIGS - 1u) % N_CONFIGS;
            break;
        case KEY_MENU:
            gHold = !gHold;
            return true;
        case KEY_7:
            gTable = false;
            return true;
        case KEY_8:
            gTable = true;
            Results_Log();
            Modem_Arm();         // drop whatever came in meanwhile: some of it is lost
            Ticks();             // that took longer than Ticks() can count
            return true;
        case KEY_F:
            gAudio = !gAudio;
            if (gAudio)
                AUDIO_AudioPathOn();
            else
                AUDIO_AudioPathOff();
            return true;
        default:
            return true;
    }
    *restart = true;
    return true;
}

// A signal is there now. `silent` is the time since the last one, in ticks.
static void Signal_Heard(uint32_t *silent)
{
    if (*silent >= FRAME_GAP_MS * TICKS_PER_MS) {
        if (gResults[gConfig].heard < 99)
            gResults[gConfig].heard++;
        if (gBurst < 99)
            gBurst++;
    }
    *silent = 0;
}

void APP_RunRadiosonde(void)
{
    // Always the test frequency, not the one the Sonde app saved
    gFreq = FREQ_DEFAULT;

    gConfig = 0;
    gHold = gTable = gAudio = false;
    Results_Clear();

    const uint16_t saved_r7E = BK4819_ReadRegister(BK4819_REG_7E);
    const uint16_t saved_r73 = BK4819_ReadRegister((BK4819_REGISTER_t)0x73);

    BACKLIGHT_TurnOn();
    AUDIO_AudioPathOff();
    Modem_Setup();

    KEY_Code_t last_key = KEY_9;   // still down from F + 9
    uint32_t   draw = 0, poll = 0;
    uint32_t   silent = BURST_GAP_MS * TICKS_PER_MS;   // since the last signal
    bool       redraw = true;

    Ticks();
    while (true) {
        const uint16_t flags = Modem_Interrupts();
        if (flags & BK4819_REG_02_FSK_RX_SYNC) {
            if (gResults[gConfig].syncs < 99)
                gResults[gConfig].syncs++;
            const uint16_t r0b = BK4819_ReadRegister(BK4819_REG_0B);  // <7:6> polarity of the sync
            // Now: the capture may take as long as the whole transmission.
            if (BK4819_GetRSSI_dBm() > SIGNAL_DBM)
                Signal_Heard(&silent);
            Modem_Capture(flags);
            Capture_Decode();
            RS41_Log("CAP cfg=%u r0B=%04X bytes=%u baud=%u hdr_err=%u pre=%u lost=%d,%d crc=%02X rx=%u ok=%u", gConfig + 1u, r0b,
                     gLastBytes, gLastBaud, gLastErr, gLastSlip.start, -gLastSlip.status, -gLastSlip.position, gDec.data.crc_ok,
                     gFramesRx, gFramesOk);
            RS41_LogHex("HEX", gCapture, gLastBytes);
            Modem_Arm();
            Ticks();             // sending the log took longer than Ticks() can count
            redraw = true;
        } else if (flags & BK4819_REG_02_FSK_RX_FINISHED) {
            Modem_Arm();
        }

        const uint32_t t = Ticks();
        if (silent < BURST_GAP_MS * TICKS_PER_MS)
            silent += t;
        draw  += t;
        poll  += t;

        if (poll > 30u * TICKS_PER_MS) {
            poll = 0;

            gRssiNow = BK4819_GetRSSI_dBm();
            if (gRssiNow > gRssiPeak)
                gRssiPeak = gRssiNow;
            if (gRssiNow > SIGNAL_DBM)
                Signal_Heard(&silent);

            const KEY_Code_t key = KEYBOARD_Poll();
            if (key != last_key) {
                last_key = key;
                bool restart = false;
                if (key != KEY_INVALID) {
                    RS41_Log("KEY %u", key);
                    if (!HandleKey(key, &restart))
                        break;
                    redraw = true;
                }
                if (restart) {
                    Modem_Setup();
                    Ticks();
                    gBurst = 0;
                }
            }
        }

        if (gBurst && silent >= BURST_GAP_MS * TICKS_PER_MS) {
            const bool next = !gHold && gBurst >= BURST_MIN;
            gBurst = 0;
            if (next) {
                gConfig = (gConfig + 1u) % N_CONFIGS;
                Modem_Setup();
                Ticks();
                redraw = true;
            }
        }

        if (draw > 500u * TICKS_PER_MS)
            RS41_Log("STAT cfg=%u rssi=%d heard=%u syncs=%u r7E=%04X r0C=%04X", gConfig + 1u, gRssiNow,
                     gResults[gConfig].heard, gResults[gConfig].syncs, BK4819_ReadRegister(BK4819_REG_7E), BK4819_ReadRegister(BK4819_REG_0C));

        if (redraw || draw > 500u * TICKS_PER_MS) {
            redraw = false;
            draw = 0;
            Render();
            BACKLIGHT_TurnOn();
        }
    }

    AUDIO_AudioPathOff();
    BK4819_WriteRegister(BK4819_REG_3F, 0);
    BK4819_WriteRegister(BK4819_REG_59, 0);
    BK4819_WriteRegister(BK4819_REG_58, 0);
    BK4819_WriteRegister(BK4819_REG_70, 0);
    BK4819_Init();
    BK4819_WriteRegister((BK4819_REGISTER_t)0x73, saved_r73);
    BK4819_WriteRegister(BK4819_REG_7E, saved_r7E);
    RADIO_SetupRegisters(true);

    ST7565_FillScreen(0);
    GUI_SelectNextDisplay(DISPLAY_MAIN);
}
