/* Radiosonde app for the UV-K5: receives RS41 telemetry on its own screen (F + 9)
 *
 * The BK4819's own FSK modem does the receiving, so no change to the radio is
 * needed. Its manual only goes up to 2400 baud, but with the settings in
 * Sonde_SetupReceiver() it manages RS41's 4800, but for a few bits it drops:
 * see RS41_Decode(). They were found with app/rs41_modem_test.c (2026-12-29).
 */

#include <stdio.h>
#include <string.h>

#include "radiosonde.h"
#include "rs41.h"
#include "rs41_log.h"
#if defined(ENABLE_APRS) && defined(ENABLE_RS41_RELAY)
// Must come before driver/bk4819.h: both define APRS_MAX_PACKET_SIZE, and
// only bk4819.h's #define is guarded against a prior definition.
#include "aprs_minimal.h"
#endif
#include "../audio.h"
#include "../bsp/dp32g030/gpio.h"
#include "../driver/backlight.h"
#include "../driver/bk4819-regs.h"
#include "../driver/bk4819.h"
#include "../driver/eeprom.h"
#include "../driver/gpio.h"
#include "../driver/keyboard.h"
#include "../driver/st7565.h"
#include "../driver/system.h"
#include "../external/printf/printf.h"
#include "../helper/battery.h"
#include "../misc.h"
#include "../radio.h"
#include "../settings.h"
#include "../ui/helper.h"
#include "../ui/ui.h"

#ifdef ENABLE_RS41_QR
extern void miniqr_encode(const char *text, uint8_t qrcode[25][25]);
#endif

extern volatile uint32_t gGlobalSysTickCounter;  // scheduler.c, 10 ms

// Frequencies are in 10 Hz
#define SONDE_FREQ_START   40000000u   // 400 MHz
#define SONDE_FREQ_END     40600000u   // 406 MHz
#define SONDE_FREQ_DEFAULT 40250050u   // 402.5005 MHz: the bench transmitter is a little high
#define SONDE_FINE_STEP    50u         // 500 Hz; the modem wants to be about that close

// The only thing kept in the EEPROM: the aprs tree's map (settings.c) leaves
// one free 8-byte row, at 0x0E28 (0x0E30 is APRS_EE_A).
#define SONDE_EEPROM       0x0E28

#define MODEM_BAUD         4920u       // RS41 is 4800; at that the modem drops far more bits
#define CAPTURE_BYTES      360u        // the preamble (40) and a frame (320)
#define STALL_10MS         6u          // no data for this long: the modem gave up
#define LOST_S             30u         // back to the signal page after this long without a frame
#define RELAY_S            30u         // between two transmissions
#define NEVER              UINT32_MAX
// The battery is measured this many seconds after the last time, plus as many again at
// random, so that it can't fall into step with a sonde. The test bench has less time.
#ifndef SONDE_BATTERY_S
#define SONDE_BATTERY_S    60u
#endif

static const uint32_t SONDE_STEPS[] = { 100000, 10000, 1000, 100 };

SondeApp_t gSondeApp;

static uint8_t gCapture[CAPTURE_BYTES];

static uint32_t Sonde_Seconds(void) { return gGlobalSysTickCounter / 100u; }

// ============================================================
// Receiver
// ============================================================

static void Sonde_Arm(void)
{
    BK4819_WriteRegister(BK4819_REG_59, 0x4000);  // clear RX FIFO
    BK4819_WriteRegister(BK4819_REG_02, 0);
    BK4819_WriteRegister(BK4819_REG_59, 0x1000);  // FSK RX on, no scrambler
}

static void Sonde_SetupReceiver(uint32_t freq)
{
    gSondeApp.frequency = freq;

    BK4819_WriteRegister(BK4819_REG_3F, 0);
    BK4819_WriteRegister(BK4819_REG_59, 0);
    BK4819_SetFrequency(freq);
    // Without this the front end stays on whatever band the main screen used
    BK4819_PickRXFilterPathBasedOnFrequency(freq);
    BK4819_WriteRegister(BK4819_REG_30, 0);
    BK4819_RX_TurnOn();

    // The widest filters, and the audio ones off
    BK4819_WriteRegister(BK4819_REG_43,
        (7u << 12) | (7u << 9) | (4u << 6) | (2u << 4) | (1u << 3));
    BK4819_WriteRegister(BK4819_REG_2B,
        BK4819_ReadRegister(BK4819_REG_2B) | (1u << 10) | (1u << 9) | (1u << 8));
    BK4819_WriteRegister(BK4819_REG_4D, 0);       // squelch open
    BK4819_WriteRegister(BK4819_REG_4E, 0x206F);
    BK4819_InitAGC(false);
    BK4819_SetAGC(true);
    BK4819_ToggleGpioOut(BK4819_GPIO0_PIN28_RX_ENABLE, true);
    BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, false);
    BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, false);
    BK4819_SetAF(BK4819_AF_FM);
    BK4819_WriteRegister((BK4819_REGISTER_t)0x73,  // <4> automatic frequency correction off
        BK4819_ReadRegister((BK4819_REGISTER_t)0x73) | (1u << 4));

    // The modem
    BK4819_WriteRegister(BK4819_REG_70, (1u << 7) | 96u);
    BK4819_WriteRegister(BK4819_REG_72, (uint16_t)((MODEM_BAUD * 103244u + 5000u) / 10000u));
    BK4819_WriteRegister(BK4819_REG_58,
        (3u << 8) |                               // RX gain
        (3u << 6) |                               // FSK enable
        (4u << 1) |                               // RX bandwidth for 2400 baud, the best there is
        (1u << 0));                               // FSK enable
    // It starts on the preamble, 0101..., in either polarity.
    BK4819_WriteRegister(BK4819_REG_5A, 0xAAAA);
    BK4819_WriteRegister(BK4819_REG_5B, 0xAAAA);
    BK4819_WriteRegister(BK4819_REG_5C, 0xAA30);  // its own CRC off
    const uint16_t len = CAPTURE_BYTES - 1u;
    BK4819_WriteRegister(BK4819_REG_5D, (uint16_t)((len & 0xFFu) << 8) | (uint16_t)((len >> 8) << 5));
    BK4819_WriteRegister(BK4819_REG_5E, (64u << 3) | 4u);  // RX FIFO "almost full" at 4 words of 8
    BK4819_WriteRegister(BK4819_REG_3F,
        BK4819_REG_02_FSK_RX_SYNC | BK4819_REG_02_FSK_FIFO_ALMOST_FULL | BK4819_REG_02_FSK_RX_FINISHED);

    Sonde_Arm();
}

static uint16_t Sonde_Interrupts(void)
{
    if (!(BK4819_ReadRegister(BK4819_REG_0C) & 1u))
        return 0;
    BK4819_WriteRegister(BK4819_REG_02, 0);
    return BK4819_ReadRegister(BK4819_REG_02);
}

// Takes what follows a sync into gCapture; 0.6 s for all of it. `flags` are the
// interrupts already fetched. Returns the number of bytes.
static uint16_t Sonde_Capture(uint16_t flags)
{
    uint16_t count = 0;
    uint32_t last  = gGlobalSysTickCounter;

    while (true) {
        uint8_t words = 0;
        if (flags & BK4819_REG_02_FSK_FIFO_ALMOST_FULL)
            words = 4;
        if (flags & BK4819_REG_02_FSK_RX_FINISHED)
            words = 8;
        if (words)
            last = gGlobalSysTickCounter;
        while (words-- && count < CAPTURE_BYTES) {
            const uint16_t w = BK4819_ReadRegister(BK4819_REG_5F);
            gCapture[count++] = (uint8_t)w;
            gCapture[count++] = (uint8_t)(w >> 8);
        }
        if (count >= CAPTURE_BYTES || (flags & BK4819_REG_02_FSK_RX_FINISHED) ||
            gGlobalSysTickCounter - last > STALL_10MS)
            return count;
        flags = Sonde_Interrupts();
    }
}

static void Sonde_SaveFrequency(void)
{
    // A write is always a full 8-byte row
    uint32_t row[2];
    EEPROM_ReadBuffer(SONDE_EEPROM, row, sizeof(row));
    if (row[0] == gSondeApp.frequency)
        return;
    row[0] = gSondeApp.frequency;
    row[1] = 0;
    EEPROM_WriteBuffer(SONDE_EEPROM, row);
}

// ============================================================
// Display
// ============================================================

static void Sonde_DrawPixel(int x, int y) {
    if (x < 0 || x >= 128 || y < 0 || y >= 64) return;

    if (y < 8)
        gStatusLine[x] |= 1 << y;                        // line 0
    else
        gFrameBuffer[y / 8 - 1][x] |= 1 << (y % 8);      // lines 1 to 7
}

static void Sonde_DrawStatusBar(void)
{
    const char *title = "SONDE";
#if defined(ENABLE_APRS) && defined(ENABLE_RS41_RELAY)
    if (gSondeApp.relay_armed)
        title = "SONDE*";                 // PTT toggles it
#ifdef ENABLE_RS41_RELAY_TEST
    char waiting[] = "SONDE0";
    if (gSondeApp.relay_wait > 0) {
        waiting[5] += gSondeApp.relay_wait;   // seconds to go
        title = waiting;
    }
#endif
#endif
    if (gBatteryDisplayLevel < 2 && (gGlobalSysTickCounter & 128u))
        title = "LOWBAT";                 // blinks
    UI_PrintStringSmallBufferNormal(title, gStatusLine);

    // The last 8 seconds: | a position, - only an ID, . nothing. Offset 42, not
    // 36: this font puts its first glyph a pixel in, and "SONDE*" ends there.
    char hstr[9];
    for (uint8_t i = 0; i < 8; i++)
        hstr[i] = gSondeApp.history[(gSondeApp.history_ptr + i) & 7u];
    hstr[8] = 0;
    UI_PrintStringSmallBufferNormal(hstr, gStatusLine + 42);

    // Signal: -120 to -60 dBm in 24 pixels
    int len = (gSondeApp.last_rssi + 120) * 24 / 60;
    if (len > 24)
        len = 24;
    for (int i = 0; i < len; i++)
        for (int j = 1; j < 5; j++)
            Sonde_DrawPixel(100 + i, j);
}

static void Sonde_Line(uint8_t n, const char *s) { GUI_DisplaySmallest(s, 0, n * 8u, false, true); }

static void Sonde_DrawDiagnostic(void)
{
    char str[40];

    sprintf(str, "SIGNAL %d DBM", gSondeApp.last_rssi);
    Sonde_Line(1, str);
    sprintf(str, "STARTS %u  FRAMES %u", gSondeApp.syncs, (unsigned)gSondeApp.decoder.frames_received);
    Sonde_Line(2, str);
    sprintf(str, "WITH ID %u  POSITION %u", (unsigned)gSondeApp.decoder.frames_crc_ok, gSondeApp.positions);
    Sonde_Line(3, str);
#ifdef ENABLE_RS41_REPAIR
    sprintf(str, "REPAIRED %u", gSondeApp.decoder.frames_repaired);
    Sonde_Line(4, str);
#endif
    Sonde_Line(5, "SIDE KEYS: 500 HZ UP, DOWN");
    Sonde_Line(6, "* STEP  F SOUND  7 8 PAGES");
}

static void Sonde_DrawAngle(uint8_t line, const char *name, int32_t v_1e6, const char *hemispheres)
{
    char str[32];
    const bool     minus = v_1e6 < 0;
    const uint32_t v     = minus ? -v_1e6 : v_1e6;

    sprintf(str, "%s: %u.%04u %c", name, (unsigned)(v / 1000000u), (unsigned)(v % 1000000u / 100u), hemispheres[minus]);
    Sonde_Line(line, str);
}

static void Sonde_DrawData(const RS41_Data_t *d)
{
    char str[40];

    if (!d->valid) {
        Sonde_Line(1, "NO SONDE YET");
        return;
    }

    sprintf(str, "ID: %.8s  #%u  %uS AGO", d->sonde_id, d->frame_nr,
            (unsigned)(Sonde_Seconds() - gSondeApp.last_frame_s));
    Sonde_Line(1, str);

    if (d->has_pos) {
        Sonde_DrawAngle(2, "Lat", d->lat_1e6, "NS");
        Sonde_DrawAngle(3, "Lon", d->lon_1e6, "EW");
        sprintf(str, "Alt: %ldm  Sat:%u", (long)(d->alt_cm / 100), d->numSV);
        Sonde_Line(4, str);
        sprintf(str, "Vel: H:%dm/s V:%dm/s", d->vH_cm / 100, d->vV_cm / 100);
        Sonde_Line(5, str);
    } else {
        Sonde_Line(2, "NO POSITION YET");
    }

    sprintf(str, "%02u:%02u:%02u  %u.%uV", d->gps_hour, d->gps_min, d->gps_sec,
            d->batt_mv / 1000, d->batt_mv % 1000 / 100);
    Sonde_Line(6, str);
}

#ifdef ENABLE_RS41_QR
static void Sonde_DrawQRCode(const RS41_Data_t *d) {
    if (!d->has_pos) {
        GUI_DisplaySmallest("NO GPS DATA", 0, 24, false, true);
        return;
    }

    char url[64];
    int32_t lat_deg = d->lat_1e6 / 1000000;
    int32_t lat_frac = d->lat_1e6 % 1000000;
    if (lat_frac < 0) lat_frac = -lat_frac;
    int32_t lon_deg = d->lon_1e6 / 1000000;
    int32_t lon_frac = d->lon_1e6 % 1000000;
    if (lon_frac < 0) lon_frac = -lon_frac;

    // geo:lat,lon
    sprintf(url, "geo:%ld.%04ld,%ld.%04ld",
            (long)lat_deg, (long)(lat_frac / 100),
            (long)lon_deg, (long)(lon_frac / 100));

    static uint8_t qrcode[25][25];
    miniqr_encode(url, qrcode);

    int size = 25; // Fixed size for version 2
    int scale_x = 3; // 3x2 scaling compensates for the tall pixels of the UV-K5 LCD
    int scale_y = 2;

    // Center the QR code, but shift slightly up to avoid the bottom black bezel
    // and provide a guaranteed white quiet zone.
    int offset_x = (128 - size * scale_x) / 2;
    int offset_y = 6; // 6 pixels of white at top, perfectly centers the 50px tall QR code

    // White, the title line too; the rest is already
    memset(gStatusLine, 0, sizeof(gStatusLine));

    // Draw QR
    for (int y = 0; y < size; y++) {
        for (int x = 0; x < size; x++) {
            if (!qrcode[y][x])
                continue;
            for (int dy = 0; dy < scale_y; dy++) {
                for (int dx = 0; dx < scale_x; dx++) {
                    Sonde_DrawPixel(offset_x + x * scale_x + dx, offset_y + y * scale_y + dy);
                }
            }
        }
    }
}
#endif // ENABLE_RS41_QR


static void Sonde_Render(void)
{
    static const char *const steps[] = {"1M", "100k", "10k", "1k"};
    char str[32];

    UI_DisplayClear();
    memset(gStatusLine, 0, sizeof(gStatusLine));

    Sonde_DrawStatusBar();

    const RS41_Data_t *d = &gSondeApp.decoder.data;

#ifdef ENABLE_RS41_QR
    if (gSondeApp.mode == SONDE_MODE_QR) {
        Sonde_DrawQRCode(d);
    } else
#endif
    {
        sprintf(str, "FREQ:%u.%04u  STEP %s", (unsigned)(gSondeApp.frequency / 100000u),
                (unsigned)(gSondeApp.frequency % 100000u / 10u), steps[gSondeApp.step_idx]);
        Sonde_Line(0, str);
        if (gSondeApp.mode == SONDE_MODE_DIAGNOSTIC)
            Sonde_DrawDiagnostic();
        else
            Sonde_DrawData(d);
    }

    ST7565_BlitStatusLine();
    ST7565_BlitFullScreen();
}

// ============================================================
// Keys. Returns true to leave.
// ============================================================

// Another frequency, so probably another sonde
static void Sonde_Tune(uint32_t freq)
{
    RS41_Init(&gSondeApp.decoder);
    gSondeApp.syncs = gSondeApp.positions = 0;
    gSondeApp.last_frame_s = NEVER;
    Sonde_SetupReceiver(freq);
}

// The same sonde, a little closer
static void Sonde_FineTune(int32_t by)
{
    const uint32_t freq = gSondeApp.frequency + by;
    if (freq >= SONDE_FREQ_START && freq <= SONDE_FREQ_END)
        Sonde_SetupReceiver(freq);
}

static bool Sonde_HandleKey(KEY_Code_t key)
{
    const uint32_t step = SONDE_STEPS[gSondeApp.step_idx];

    switch (key) {
        case KEY_EXIT:
            return true;

        case KEY_UP:
            Sonde_Tune((gSondeApp.frequency + step > SONDE_FREQ_END) ? SONDE_FREQ_START : gSondeApp.frequency + step);
            break;

        case KEY_DOWN:
            Sonde_Tune((gSondeApp.frequency < SONDE_FREQ_START + step) ? SONDE_FREQ_END : gSondeApp.frequency - step);
            break;

        case KEY_SIDE1:
            Sonde_FineTune(SONDE_FINE_STEP);
            break;

        case KEY_SIDE2:
            Sonde_FineTune(-(int32_t)SONDE_FINE_STEP);
            break;

        case KEY_STAR:
            gSondeApp.step_idx = (gSondeApp.step_idx + 1u) % 4u;
            break;

        case KEY_0: case KEY_1: case KEY_2: case KEY_3: case KEY_4: case KEY_5: case KEY_6:
            Sonde_Tune(SONDE_FREQ_START + (key - KEY_0) * 100000u);  // 400 to 406 MHz
            break;

        case KEY_7:
            gSondeApp.mode = SONDE_MODE_DIAGNOSTIC;
            break;

        case KEY_8:
            gSondeApp.mode = SONDE_MODE_MONITOR;
            break;

#ifdef ENABLE_RS41_QR
        case KEY_9:
            gSondeApp.mode = SONDE_MODE_QR;
            break;
#elif defined(ENABLE_APRS) && defined(ENABLE_RS41_RELAY) && defined(ENABLE_RS41_RELAY_TEST)
        case KEY_9:
            // Dev/test aid - see the ENABLE_RS41_RELAY_TEST comment in the
            // Makefile. Deliberate one-shot action: fires immediately like
            // the stock firmware's own "Send"/"BEACON" menu items, not
            // gated by relay_armed, but still respects the cooldown.
            if (gSondeApp.relay_cooldown == 0 && APRS_Configured()) {
                APRS_BeaconItem("TEST0001", 45000000, -93000000, 1000000);  // 45 N 93 W 10000 m
                gSondeApp.relay_cooldown = RELAY_S;
                Sonde_SetupReceiver(gSondeApp.frequency);
            }
            break;
#endif

        case KEY_F:
            // Sound: only for listening, the modem doesn't need it
            gSondeApp.audio_enabled = !gSondeApp.audio_enabled;
            if (gSondeApp.audio_enabled)
                AUDIO_AudioPathOn();
            else
                AUDIO_AudioPathOff();
            break;

        default:
            break;
    }

    return false;
}

// ============================================================
// Main loop: takes over from the main one, like APP_RunSpectrum()
// ============================================================

// A capture is in gCapture.
static void Sonde_Decode(uint16_t bytes)
{
    RS41_Decoder_t *dec = &gSondeApp.decoder;
    const RS41_Data_t *d = &dec->data;
#ifdef ENABLE_RS41_LOG
    const uint32_t started = gGlobalSysTickCounter;
#endif
    const bool heard = RS41_Decode(dec, gCapture, bytes * 8u);

#ifdef ENABLE_RS41_LOG
    const unsigned took_ms = (unsigned)(gGlobalSysTickCounter - started) * 10u;
#ifdef ENABLE_RS41_REPAIR
    const unsigned tries = dec->repair_tries;
#else
    const unsigned tries = 0;
#endif
    RS41_Log("CAP freq=%lu bytes=%u crc=%02X taken=%u rep=%u ms=%u rx=%lu ok=%lu", (unsigned long)gSondeApp.frequency * 10u,
             bytes, d->crc_ok, heard, tries, took_ms, (unsigned long)dec->frames_received, (unsigned long)dec->frames_crc_ok);
    RS41_LogHex("HEX", gCapture, bytes);
    if (heard)
        RS41_LogFrame(d);
#endif
    if (!heard)
        return;

    const bool position = d->crc_ok & RS41_CRC_GPS3;

    // Show it, but only the first: the user may want the other page
    if (gSondeApp.mode == SONDE_MODE_DIAGNOSTIC &&
        (gSondeApp.last_frame_s == NEVER || Sonde_Seconds() - gSondeApp.last_frame_s >= LOST_S))
        gSondeApp.mode = SONDE_MODE_MONITOR;
    gSondeApp.last_frame_s = Sonde_Seconds();
    if (position) {
        gSondeApp.positions++;
        gSondeApp.pending_history = '|';
    } else if (gSondeApp.pending_history == '.') {
        gSondeApp.pending_history = '-';
    }
    Sonde_SaveFrequency();

#if defined(ENABLE_APRS) && defined(ENABLE_RS41_RELAY)
    // Relay the fix over APRS: armed (PTT), a position in this very frame, and
    // no more than one every 30 s: a sonde sends one a second, which is far too
    // much for a shared channel.
    if (gSondeApp.relay_armed && gSondeApp.relay_cooldown == 0 && position && APRS_Configured()) {
        gSondeApp.relay_cooldown = RELAY_S;
#ifdef ENABLE_RS41_RELAY_TEST
        // One radio may be both the sonde and the APRS receiver: Sonde_EverySecond()
        // sends this fix once that has had the time to change over.
        gSondeApp.relay_fix  = *d;
        gSondeApp.relay_wait = RS41_RELAY_TEST_WAIT;
#else
        APRS_BeaconItem(d->sonde_id, d->lat_1e6, d->lon_1e6, d->alt_cm);
        // That used another frequency.
        Sonde_SetupReceiver(gSondeApp.frequency);
#endif
    }
#endif
}

static void Sonde_EverySecond(void)
{
    gSondeApp.history[gSondeApp.history_ptr] = gSondeApp.pending_history;
    gSondeApp.history_ptr     = (gSondeApp.history_ptr + 1u) & 7u;
    gSondeApp.pending_history = '.';

#if defined(ENABLE_APRS) && defined(ENABLE_RS41_RELAY)
    if (gSondeApp.relay_cooldown > 0)
        gSondeApp.relay_cooldown--;
#ifdef ENABLE_RS41_RELAY_TEST
    if (gSondeApp.relay_wait > 0 && --gSondeApp.relay_wait == 0) {
        const RS41_Data_t *d = &gSondeApp.relay_fix;
        APRS_BeaconItem(d->sonde_id, d->lat_1e6, d->lon_1e6, d->alt_cm);
        Sonde_SetupReceiver(gSondeApp.frequency);
    }
#endif
#endif

    if (gSondeApp.last_frame_s != NEVER && Sonde_Seconds() - gSondeApp.last_frame_s == LOST_S &&
        gSondeApp.mode == SONDE_MODE_MONITOR) {
        gSondeApp.mode = SONDE_MODE_DIAGNOSTIC;
    }

#ifdef ENABLE_RS41_LOG
    RS41_Log("STAT freq=%lu rssi=%d syncs=%u rx=%lu ok=%lu pos=%u", (unsigned long)gSondeApp.frequency * 10u,
             gSondeApp.last_rssi, gSondeApp.syncs, (unsigned long)gSondeApp.decoder.frames_received,
             (unsigned long)gSondeApp.decoder.frames_crc_ok, gSondeApp.positions);
#endif
}

void APP_RunRadiosonde(void)
{
    memset(&gSondeApp, 0, sizeof(gSondeApp));
    gSondeApp.mode            = SONDE_MODE_DIAGNOSTIC;
    gSondeApp.frequency       = SONDE_FREQ_DEFAULT;
    gSondeApp.step_idx        = 1;         // 100 kHz
    gSondeApp.pending_history = '.';
    gSondeApp.last_frame_s    = NEVER;
    memset(gSondeApp.history, ' ', sizeof(gSondeApp.history));

    uint32_t saved;
    EEPROM_ReadBuffer(SONDE_EEPROM, &saved, sizeof(saved));
    if (saved >= SONDE_FREQ_START && saved <= SONDE_FREQ_END)
        gSondeApp.frequency = saved;

    // BK4819_Init() doesn't put this one back
    const uint16_t saved_r73 = BK4819_ReadRegister((BK4819_REGISTER_t)0x73);

    BACKLIGHT_TurnOn();
    // The main screen usually leaves it on, and this is loud noise
    AUDIO_AudioPathOff();
    Sonde_SetupReceiver(gSondeApp.frequency);

    KEY_Code_t last_key    = KEY_9;        // still down from F + 9
    uint32_t   last_poll   = gGlobalSysTickCounter;
    uint32_t   last_draw   = last_poll - 50u;
    uint32_t   battery_due = last_poll + SONDE_BATTERY_S * 100u;
    uint32_t   last_second = Sonde_Seconds();
#if defined(ENABLE_APRS) && defined(ENABLE_RS41_RELAY)
    bool       ptt_was_down = true;
#endif

    while (true) {
        const uint16_t flags = Sonde_Interrupts();
        if (flags & BK4819_REG_02_FSK_RX_SYNC) {
            gSondeApp.syncs++;
            Sonde_Decode(Sonde_Capture(flags));
            Sonde_Arm();
        } else if (flags & BK4819_REG_02_FSK_RX_FINISHED) {
            Sonde_Arm();
        }

        if (gGlobalSysTickCounter - last_poll >= 3u) {
            last_poll = gGlobalSysTickCounter;
            gSondeApp.last_rssi = BK4819_GetRSSI_dBm();

#if defined(ENABLE_APRS) && defined(ENABLE_RS41_RELAY)
            APRS_TxCooldown();   // without this the relay only ever sends once

            // PTT isn't in KEY_Code_t here (KEYBOARD_Poll never returns KEY_PTT).
            // It arms and disarms the relay; it doesn't transmit.
            const bool ptt_down = !GPIO_CheckBit(&GPIOC->DATA, GPIOC_PIN_PTT);
            if (ptt_down && !ptt_was_down) {
                gSondeApp.relay_armed = !gSondeApp.relay_armed;
#ifdef ENABLE_RS41_RELAY_TEST
                if (gSondeApp.relay_wait > 0)
                    gSondeApp.relay_wait = gSondeApp.relay_cooldown = 0;   // not sent after all
#endif
                AUDIO_PlayBeep(gSondeApp.relay_armed ? BEEP_440HZ_500MS : BEEP_500HZ_60MS_DOUBLE_BEEP);
                Sonde_SetupReceiver(gSondeApp.frequency);   // the beep used the chip
            }
            ptt_was_down = ptt_down;
#endif

            const KEY_Code_t key = KEYBOARD_Poll();
            if (key != last_key) {
                last_key = key;
                if (key != KEY_INVALID) {
                    if (Sonde_HandleKey(key))
                        break;
                    last_draw = gGlobalSysTickCounter - 50u;   // show it now
                }
            }
        }

        if (Sonde_Seconds() != last_second) {
            last_second = Sonde_Seconds();
            Sonde_EverySecond();
        }

        // Not while a frame comes in: Sonde_Capture() has taken all of it by now
        if ((int32_t)(gGlobalSysTickCounter - battery_due) >= 0) {
            BATTERY_Measure();
            const uint32_t now    = gGlobalSysTickCounter;
            const uint32_t random = (now * 2654435769u) >> 16;
            battery_due = now + SONDE_BATTERY_S * 100u + random * (SONDE_BATTERY_S * 100u) / 65536u;
        }

        if (gGlobalSysTickCounter - last_draw >= 50u) {
            last_draw = gGlobalSysTickCounter;
            Sonde_Render();
            BACKLIGHT_TurnOn();
        }
    }

    Sonde_SaveFrequency();

    AUDIO_AudioPathOff();
    BK4819_WriteRegister(BK4819_REG_3F, 0);
    BK4819_WriteRegister(BK4819_REG_59, 0);
    BK4819_WriteRegister(BK4819_REG_58, 0);
    BK4819_WriteRegister(BK4819_REG_70, 0);
    BK4819_Init();
    BK4819_WriteRegister((BK4819_REGISTER_t)0x73, saved_r73);
    RADIO_SetupRegisters(true);

    ST7565_FillScreen(0);
    GUI_SelectNextDisplay(DISPLAY_MAIN);
}
