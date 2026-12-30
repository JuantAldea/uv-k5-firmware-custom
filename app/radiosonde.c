/* Radiosonde app for the UV-K5: receives and sends RS41 telemetry on its own screen
 * (F + 9). Each only if it is built in: ENABLE_RS41_RX and ENABLE_RS41_TX.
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
#include "rs41_serial.h"
#include "uart.h"
#ifdef ENABLE_APRS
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
#include "../driver/uart.h"
#include "../external/printf/printf.h"
#include "../frequencies.h"
#include "../functions.h"
#include "../helper/battery.h"
#include "../misc.h"
#include "../radio.h"
#include "../settings.h"
#include "../ui/helper.h"
#include "../ui/ui.h"
#include "app.h"

#ifdef ENABLE_RS41_QR
extern void miniqr_encode(const char *text, uint8_t qrcode[25][25]);
#endif

extern volatile uint32_t gGlobalSysTickCounter;  // scheduler.c, 10 ms

// Sending on PTT. The transmit test has its own way.
#if defined(ENABLE_RS41_TX) && !defined(ENABLE_RS41_TX_TEST)
#define SONDE_SENDS
#endif

// Commands on the cable are the main loop's job, which doesn't run meanwhile
#if defined(ENABLE_RS41_PC) || defined(ENABLE_APRS_TX_PC) || defined(ENABLE_APRS_RX_PC)
#define SONDE_POLLS_SERIAL
#endif

// Frequencies are in 10 Hz
#define SONDE_FREQ_START   40000000u   // 400 MHz
#define SONDE_FREQ_END     40600000u   // 406 MHz
#define SONDE_FREQ_DEFAULT 40250050u   // 402.5005 MHz: the bench transmitter is a little high
#define SONDE_FINE_STEP    50u         // 500 Hz; the modem wants to be about that close

#ifdef ENABLE_RS41_TX_TEST
// Set by the Makefile; see ENABLE_RS41_TX_TEST there.
#ifndef RS41_TX_TEST_FREQUENCY
#define RS41_TX_TEST_FREQUENCY 43350000   // 433.500 MHz
#endif
#endif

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

#ifdef ENABLE_RS41_RX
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
#else
static void Sonde_SetupReceiver(uint32_t freq) { gSondeApp.frequency = freq; }
#endif // ENABLE_RS41_RX

#ifdef ENABLE_APRS_TX
// An APRS packet may have gone out, the relay's or one that a PC asked for: that
// used another frequency.
static void Sonde_AfterAprs(void)
{
    if (APRS_TookRadio())
        Sonde_SetupReceiver(gSondeApp.frequency);
}
#endif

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

#ifdef ENABLE_RS41_RX
static void Sonde_DrawPixel(int x, int y) {
    if (x < 0 || x >= 128 || y < 0 || y >= 64) return;

    if (y < 8)
        gStatusLine[x] |= 1 << y;                        // line 0
    else
        gFrameBuffer[y / 8 - 1][x] |= 1 << (y % 8);      // lines 1 to 7
}
#endif

static void Sonde_DrawStatusBar(void)
{
    const char *title = "SONDE";
#ifdef ENABLE_RS41_RELAY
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

#ifdef ENABLE_RS41_RX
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
#endif
}

static void Sonde_Line(uint8_t n, const char *s) { GUI_DisplaySmallest(s, 0, n * 8u, false, true); }

#ifdef SONDE_SENDS
static uint8_t sonde_power = RS41_TX_POWER;

static void Sonde_DrawSend(void)
{
    char str[40];

    Sonde_Line(1, "HOLD PTT TO SEND RS41");
    sprintf(str, "ID: %s  POWER %u OF 3", RS41_TX_ID, sonde_power);
    Sonde_Line(2, str);
    Sonde_Line(3, "UP DOWN WHILE SENDING: POWER");
    Sonde_Line(5, "SIDE KEYS: 500 HZ UP, DOWN");
#ifdef ENABLE_RS41_RX
    Sonde_Line(6, "* STEP  MENU RECEIVE");
#else
    Sonde_Line(6, "* STEP");
#endif
}
#endif

#ifdef ENABLE_RS41_RX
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
#ifdef SONDE_SENDS
    Sonde_Line(5, "SIDE KEYS 500 HZ  MENU SEND");
#else
    Sonde_Line(5, "SIDE KEYS: 500 HZ UP, DOWN");
#endif
#ifdef ENABLE_RS41_TX_TEST
    Sonde_Line(6, "* STEP F SOUND 7 8 PAGES PTT TX");
#else
    Sonde_Line(6, "* STEP  F SOUND  7 8 PAGES");
#endif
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
#endif // ENABLE_RS41_RX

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

#ifdef ENABLE_RS41_QR
    if (gSondeApp.mode == SONDE_MODE_QR) {
        Sonde_DrawQRCode(&gSondeApp.decoder.data);
    } else
#endif
    {
        sprintf(str, "FREQ:%u.%04u  STEP %s", (unsigned)(gSondeApp.frequency / 100000u),
                (unsigned)(gSondeApp.frequency % 100000u / 10u), steps[gSondeApp.step_idx]);
        Sonde_Line(0, str);
#ifdef SONDE_SENDS
        if (gSondeApp.mode == SONDE_MODE_SEND)
            Sonde_DrawSend();
#endif
#ifdef ENABLE_RS41_RX
        if (gSondeApp.mode == SONDE_MODE_DIAGNOSTIC)
            Sonde_DrawDiagnostic();
        else if (gSondeApp.mode == SONDE_MODE_MONITOR)
            Sonde_DrawData(&gSondeApp.decoder.data);
#endif
    }

    ST7565_BlitStatusLine();
    ST7565_BlitFullScreen();
}

#ifdef SONDE_POLLS_SERIAL
static void Sonde_PollSerial(void)
{
    if (UART_IsCommandAvailable())
        UART_HandleCommand();
}
#endif

#ifdef ENABLE_RS41_TX
// ============================================================
// Sending
// ============================================================

static bool Sonde_PttDown(void)
{
    return !GPIO_CheckBit(&GPIOC->DATA, GPIOC_PIN_PTT);
}

static VFO_Info_t sonde_saved_vfo;

// Power levels for a table with no attenuator, all far below the lowest normal one:
// 1 and 2 with the amplifier off, so only what leaks through is sent; 3 with it on
// but without bias. How strong each is: see RS41_TX_POWER in the Makefile.
#define TX_POWER_MAX    3u

#ifdef ENABLE_RS41_TX_TEST
static uint8_t sonde_power = RS41_TX_POWER;
#endif

static void Sonde_SetPower(uint8_t level)
{
    static const uint8_t reg_36[TX_POWER_MAX] = {0x22, 0x3F, 0xA2};
    sonde_power = (level < 1u) ? 1u : (level > TX_POWER_MAX) ? TX_POWER_MAX : level;
    BK4819_WriteRegister(BK4819_REG_36, reg_36[sonde_power - 1u]);
    BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, sonde_power == TX_POWER_MAX);
}

// Keys the transmitter through the normal RADIO_PrepareTX() gate like every other
// transmission. False if that refused.
static bool Sonde_TxBegin(uint32_t freq)
{
    // It sends on the RX VFO, which dual watch may have left on the other one.
    gEeprom.RX_VFO = gEeprom.TX_VFO;
    gRxVfo         = gTxVfo;

    // A plain one: FM, simplex, no tones, no busy lock. What the main screen is set
    // to must not matter; its mode or locks made this refuse to transmit. The
    // radio's own F Lock still counts.
    sonde_saved_vfo = *gTxVfo;
    RADIO_InitInfo(gTxVfo, FREQ_CHANNEL_FIRST + BAND6_400MHz, freq);   // the airband's channel would make it AM
    gTxVfo->TXP_CalculatedSetting = 0;     // nothing more than asked for at key-up
    BATTERY_Measure();
    gTxAmplifierLater = true;
    RADIO_PrepareTX();
    gTxAmplifierLater = false;
    // It has beeped if it refused: battery, or a frequency this build or F_LOCK
    // doesn't allow.
    if (gCurrentFunction != FUNCTION_TRANSMIT)
        return false;
    Sonde_SetPower(sonde_power);
    return true;
}

static void Sonde_TxEnd(bool keyed)
{
    if (keyed) {
        APP_EndTransmission();
        FUNCTION_Select(FUNCTION_FOREGROUND);
    }
    *gTxVfo = sonde_saved_vfo;
    RADIO_SelectVfos();
    Sonde_SetupReceiver(gSondeApp.frequency);
}

static void Sonde_TxShow(const char *top, const char *line, const char *bottom)
{
    UI_DisplayClear();
    GUI_DisplaySmallest(top, 0, 8, false, true);
    GUI_DisplaySmallest(line, 0, 24, false, true);
    GUI_DisplaySmallest(bottom, 0, 40, false, true);
    ST7565_BlitFullScreen();
}

// Not back to the screen, or out to the main one, with a key still held: the main
// screen would transmit.
static void Sonde_TxWaitForKeys(void)
{
    while (Sonde_PttDown() || KEYBOARD_Poll() != KEY_INVALID)
        SYSTEM_DelayMs(20);
    SYSTEM_DelayMs(50);
}

#ifdef SONDE_SENDS
#define TX_LEAD_10MS    40u         // plain carrier before the first frame: receivers want it settled
#define TX_SECONDS_MAX  180u        // of one press on the radio

// Data on the programming cable may reach the PTT line, so it has to be down all
// the time: a byte holds it for 0.25 ms at most.
static bool Sonde_PttPressed(void)
{
    for (uint8_t i = 0; i < 20; i++) {
        if (!Sonde_PttDown())
            return false;
        SYSTEM_DelayMs(1);
    }
    return true;
}

static void Sonde_BatteryText(char *s)
{
    sprintf(s, "BATTERY TOO %s: %u.%02u V", gBatteryDisplayLevel ? "HIGH" : "LOW",
            gBatteryVoltageAverage / 100u, gBatteryVoltageAverage % 100u);
}

// A frame a second, as a sonde does, on the screen's frequency, while PTT is held
// on the radio or by the PC. They are the PC's frames if it sends any, or else a
// pretended flight's. That goes on between presses, so the frame number shows how
// long it was. Up and down change the power. It stops when the battery is low.
static void Sonde_Transmit(void)
{
    static const RS41_TxTrial_t modem = {.method = RS41_TX_MODEM, .gain = 80};
    static uint32_t flight_start;
    RS41_TxData_t data;
    char top[24], line[40], bottom[40];

    static_assert(sizeof(RS41_TX_ID) == sizeof(data.id) + 1, "RS41_TX_ID: 8 characters");
    memcpy(data.id, RS41_TX_ID, sizeof(data.id));

    if (flight_start == 0)
        flight_start = gGlobalSysTickCounter;

    const bool keyed   = Sonde_TxBegin(gSondeApp.frequency);
    bool       refused = !keyed;
    if (!keyed) {
        // The reasons RADIO_PrepareTX() has, in its order
        if (TX_freq_check(gSondeApp.frequency) != 0 && gTxVfo->TX_LOCK)
            sprintf(line, "FREQUENCY LOCKED: F LOCK %u", gSetting_F_LOCK);
        else if (SerialConfigInProgress())
            strcpy(line, "A PC PROGRAM IS SETTING IT UP");
        else if (gBatteryDisplayLevel == 0 || gBatteryDisplayLevel > 6)
            Sonde_BatteryText(line);
        else
            strcpy(line, "CHANNEL BUSY");
    } else {
        // Between frames, too, there must be nothing but the carrier
        const uint16_t mic = BK4819_ReadRegister(BK4819_REG_7D);
        const uint16_t css = BK4819_ReadRegister(BK4819_REG_51);
        BK4819_WriteRegister(BK4819_REG_7D, mic & ~0x1Fu);
        BK4819_WriteRegister(BK4819_REG_51, 0);

        uint32_t second = (gGlobalSysTickCounter + TX_LEAD_10MS - flight_start) / 100u + 1u;
        uint16_t sent   = 0;
        bool     fed    = false;
        bool     pc_power = false;
        KEY_Code_t last_key = KEY_INVALID;
        uint8_t    low = 0;
        for (uint16_t n = 0; n < TX_SECONDS_MAX || RS41_SerialKeyed(); n++, second++) {
            uint8_t    own[RS41_FRAME_LEN];
            const bool flight = !RS41_SerialFed();
            if (flight) {
                RS41_TxFlight(&data, (uint16_t)second);
                RS41_BuildFrame(own, &data);
            }

            bool stop = false;
            while (!stop && (int32_t)(gGlobalSysTickCounter - flight_start - second * 100u) < 0) {
#ifdef SONDE_POLLS_SERIAL
                Sonde_PollSerial();
#endif
                // Never the flight after the PC's frames: they'd be taken for one sonde's
                stop = (!Sonde_PttDown() && !RS41_SerialKeyed()) || (fed && !RS41_SerialFed());
                const uint8_t power = RS41_SerialTakePower();
                if (power != RS41_SERIAL_SAME_POWER) {
                    Sonde_SetPower(power);
                    pc_power = true;
                }
                const KEY_Code_t key = KEYBOARD_Poll();
                if (key == KEY_EXIT) {
                    RS41_SerialStop();
                    stop = true;
                } else if (key != last_key) {
                    if (key == KEY_UP)
                        Sonde_SetPower(sonde_power + 1u);
                    else if (key == KEY_DOWN)
                        Sonde_SetPower(sonde_power - 1u);
                }
                last_key = key;
                SYSTEM_DelayMs(2);
            }
            if (stop)
                break;

            // Three seconds in a row, not to stop for a dip: sending itself pulls the
            // voltage down somewhat.
            BATTERY_Measure();
            low = gBatteryDisplayLevel ? 0 : low + 1u;
            if (low == 3u) {
                Sonde_BatteryText(line);
                refused = true;
                break;
            }

            const uint8_t *frame = RS41_SerialFrame();
            fed = RS41_SerialFed();
            if (frame == NULL) {
                if (!flight || fed) {
                    Sonde_TxShow("CARRIER ON", "WAITING FOR DATA FROM THE PC", "");
                    continue;
                }
                frame = own;
            }

            const uint16_t ms = BK4819_TransmitRS41(frame, &modem, gSondeApp.frequency);
            sent++;
            sprintf(top, "SENT: %u  POWER: %u OF %u", sent, sonde_power, TX_POWER_MAX);
            if (frame != own) {
                RS41_SerialSent();
                strcpy(line, "DATA FROM THE PC");
                bottom[0] = 0;
            } else {
                sprintf(line, "ID: %.8s  #%u", data.id, data.frame_nr);
                sprintf(bottom, "%uM  %uM/S TO %u  UP %uM/S", (unsigned)RS41_TX_ALT + (unsigned)RS41_TX_CLIMB * data.frame_nr,
                        (unsigned)RS41_TX_SPEED, (unsigned)RS41_TX_COURSE, (unsigned)RS41_TX_CLIMB);
            }
#ifdef ENABLE_RS41_LOG
            RS41_Log("SENT %s n=%u ms=%u power=%u", line, sent, ms, sonde_power);
#else
            (void)ms;
#endif
            Sonde_TxShow(top, line, bottom);
        }

        // What the PC asked for ends with it: the next PTT mustn't be as strong
        if (pc_power)
            sonde_power = RS41_TX_POWER;
        BK4819_WriteRegister(BK4819_REG_7D, mic);
        BK4819_WriteRegister(BK4819_REG_51, css);
    }
    Sonde_TxEnd(keyed);
    if (refused) {
        RS41_SerialStop();
#ifdef ENABLE_RS41_TX_PC
        UART_Send("REFUSED ", 8);           // rs41_send.py looks for this
        UART_Send(line, strlen(line));
        UART_Send("\r\n", 2);
#endif
        Sonde_TxShow(keyed ? "TX STOPPED" : "TX REFUSED", line, "");
        SYSTEM_DelayMs(3000);
    }
    Sonde_TxWaitForKeys();
}
#endif

#endif

#ifdef ENABLE_RS41_TX_TEST
// Sends RS41 frames ("TEST0001") for another receiver to decode, through the
// normal RADIO_PrepareTX() gate like every other transmission. See the
// ENABLE_RS41_TX_TEST comment in the Makefile.
//
// How this chip sends 4800 baud isn't known, so PTT tries every way there is, a
// frame each; the frame number says which one a receiver heard.
static const RS41_TxTrial_t sonde_trials[] = {
    // Plan A, the FSK modem: gain (the deviation) and polarity.
    {  32, RS41_TX_MODEM,  32, false, 0, 0, 0}, {1032, RS41_TX_MODEM,  32, true, 0, 0, 0},
    {  48, RS41_TX_MODEM,  48, false, 0, 0, 0}, {1048, RS41_TX_MODEM,  48, true, 0, 0, 0},
    {  64, RS41_TX_MODEM,  64, false, 0, 0, 0}, {1064, RS41_TX_MODEM,  64, true, 0, 0, 0},
    {  80, RS41_TX_MODEM,  80, false, 0, 0, 0}, {1080, RS41_TX_MODEM,  80, true, 0, 0, 0},
    {  96, RS41_TX_MODEM,  96, false, 0, 0, 0}, {1096, RS41_TX_MODEM,  96, true, 0, 0, 0},
    { 112, RS41_TX_MODEM, 112, false, 0, 0, 0}, {1112, RS41_TX_MODEM, 112, true, 0, 0, 0},
    // Plan B, the frequency written once a bit: exact deviation and polarity,
    // if the chip takes it while it transmits.
    {2001, RS41_TX_RETUNE,       0, false, 0, 0, 0},
    {2002, RS41_TX_RETUNE_LATCH, 0, false, 0, 0, 0},
    // Plan B, a constant sub-tone level scaled once a bit. Hiram's figures for
    // the BK4829 at gain 64: 0.0903 Hz x 2^REG_40<11:8> x (252 + REG_40<7:0>).
    // So 2.4 kHz either way, then half and twice that in case the BK4819
    // differs, then the range Hiram itself uses. Which sign of the code goes up
    // is not certain either: 3xxx and 4xxx.
    {3001, RS41_TX_SUBTONE, 64, false, 0x000, 0x7AD, 241}, {4001, RS41_TX_SUBTONE, 64, true, 0x000, 0x7AD, 241},
    {3002, RS41_TX_SUBTONE, 64, false, 0x000, 0x6AD, 121}, {4002, RS41_TX_SUBTONE, 64, true, 0x000, 0x6AD, 121},
    {3003, RS41_TX_SUBTONE, 64, false, 0x000, 0x8AD, 481}, {4003, RS41_TX_SUBTONE, 64, true, 0x000, 0x8AD, 481},
    {3004, RS41_TX_SUBTONE, 64, false, 0x800, 0x8D5, 823}, {4004, RS41_TX_SUBTONE, 64, true, 0x800, 0x8D5, 823},
    // Plan B, the same level turned over once a bit.
    {3005, RS41_TX_SUBTONE_FLIP, 64, false, 0x6AD, 0x6AD, 0}, {4005, RS41_TX_SUBTONE_FLIP, 64, true, 0x6AD, 0x6AD, 0},
};

static void Sonde_TxTest(void)
{
    static const char *const names[] = {"A MODEM", "B FREQ", "B FREQ+CAL", "B SUBTONE", "B FLIP"};
    char str[32];

    const bool keyed = Sonde_TxBegin(RS41_TX_TEST_FREQUENCY);

#ifdef ENABLE_RS41_LOG
    RS41_Log("TX khz=%lu keyed=%u", (unsigned long)RS41_TX_TEST_FREQUENCY / 100u, keyed);
#endif

    bool stop     = !keyed;
    bool released = false;

    for (uint8_t i = 0; !stop && i < ARRAY_SIZE(sonde_trials); i++) {
        const RS41_TxTrial_t *t = &sonde_trials[i];
        if (RS41_TX_TEST_ONLY != 0 && t->nr != RS41_TX_TEST_ONLY)
            continue;

        uint8_t onair[RS41_FRAME_LEN];
        RS41_TxData_t data;
        RS41_TxFlight(&data, 1);
        memcpy(data.id, "TEST0001", 8);
        data.frame_nr = t->nr;
        RS41_BuildFrame(onair, &data);

        // Bare carrier first: a receiver tunes itself on the preamble, so the
        // carrier has to have settled by then.
        for (uint8_t n = 0; n < 40 && !stop; n++) {
            SYSTEM_DelayMs(10);
            if (!Sonde_PttDown())
                released = true;
            stop = (released && Sonde_PttDown()) || KEYBOARD_Poll() == KEY_EXIT;
        }
        if (stop)
            break;

        const uint16_t ms = BK4819_TransmitRS41(onair, t, RS41_TX_TEST_FREQUENCY);

        sprintf(str, "SENT %u  %u MS", t->nr, ms);
        Sonde_TxShow(names[t->method], str, "EXIT OR PTT AGAIN: STOP");
#ifdef ENABLE_RS41_LOG
        RS41_Log("SENT nr=%u method=%u gain=%u inv=%u lo=%x hi=%x ms=%u",
                 t->nr, t->method, t->gain, t->invert, t->low, t->high, ms);
#endif
    }

    if (!keyed)
        Sonde_TxShow("TX REFUSED", "BATTERY, TX OR F LOCK, NOT FM", "");
    Sonde_TxEnd(keyed);
    SYSTEM_DelayMs(1500);
    Sonde_TxWaitForKeys();
}
#endif

// ============================================================
// Keys. Returns true to leave.
// ============================================================

// Another frequency, so probably another sonde
static void Sonde_Tune(uint32_t freq)
{
#ifdef ENABLE_RS41_RX
    RS41_Init(&gSondeApp.decoder);
    gSondeApp.syncs = gSondeApp.positions = 0;
    gSondeApp.last_frame_s = NEVER;
#endif
    Sonde_SetupReceiver(freq);
}

#ifdef ENABLE_RS41_PC
bool APP_RadiosondeTune(uint32_t freq)
{
    if (freq < SONDE_FREQ_START || freq > SONDE_FREQ_END)
        return false;
    Sonde_Tune(freq);
    return true;
}

uint32_t APP_RadiosondeFrequency(void)
{
    return gSondeApp.frequency;
}
#endif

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

#if defined(SONDE_SENDS) && defined(ENABLE_RS41_RX)
        case KEY_MENU:
            gSondeApp.mode = (gSondeApp.mode == SONDE_MODE_SEND) ? SONDE_MODE_DIAGNOSTIC : SONDE_MODE_SEND;
            break;
#endif

#ifdef ENABLE_RS41_RX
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
#elif defined(ENABLE_RS41_RELAY_TEST)
        case KEY_9:
            // Dev/test aid - see the ENABLE_RS41_RELAY_TEST comment in the
            // Makefile. Deliberate one-shot action: fires immediately like
            // the stock firmware's own "Send"/"BEACON" menu items, not
            // gated by relay_armed, but still respects the cooldown.
            if (gSondeApp.relay_cooldown == 0 && APRS_Configured()) {
                APRS_BeaconItem("TEST0001", 45000000, -93000000, 1000000);  // 45 N 93 W 10000 m
                gSondeApp.relay_cooldown = RELAY_S;
                Sonde_AfterAprs();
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
#endif // ENABLE_RS41_RX

        default:
            break;
    }

    return false;
}

// ============================================================
// Main loop: takes over from the main one, like APP_RunSpectrum()
// ============================================================

#ifdef ENABLE_RS41_RX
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

#ifdef ENABLE_RS41_RELAY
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
        Sonde_AfterAprs();
#endif
    }
#endif
}

static void Sonde_EverySecond(void)
{
    gSondeApp.history[gSondeApp.history_ptr] = gSondeApp.pending_history;
    gSondeApp.history_ptr     = (gSondeApp.history_ptr + 1u) & 7u;
    gSondeApp.pending_history = '.';

#ifdef ENABLE_RS41_RELAY
    if (gSondeApp.relay_cooldown > 0)
        gSondeApp.relay_cooldown--;
#ifdef ENABLE_RS41_RELAY_TEST
    if (gSondeApp.relay_wait > 0 && --gSondeApp.relay_wait == 0) {
        const RS41_Data_t *d = &gSondeApp.relay_fix;
        APRS_BeaconItem(d->sonde_id, d->lat_1e6, d->lon_1e6, d->alt_cm);
        Sonde_AfterAprs();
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
#endif // ENABLE_RS41_RX

void APP_RunRadiosonde(void)
{
    memset(&gSondeApp, 0, sizeof(gSondeApp));
    gSondeApp.frequency       = SONDE_FREQ_DEFAULT;
    gSondeApp.step_idx        = 1;         // 100 kHz
#ifdef ENABLE_RS41_RX
    gSondeApp.mode            = SONDE_MODE_DIAGNOSTIC;
    gSondeApp.pending_history = '.';
    gSondeApp.last_frame_s    = NEVER;
    memset(gSondeApp.history, ' ', sizeof(gSondeApp.history));
#else
    gSondeApp.mode            = SONDE_MODE_SEND;
#endif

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
    RS41_SerialOpen(true);

    KEY_Code_t last_key    = KEY_9;        // still down from F + 9
    uint32_t   last_poll   = gGlobalSysTickCounter;
    uint32_t   last_draw   = last_poll - 50u;
    uint32_t   battery_due = last_poll + SONDE_BATTERY_S * 100u;
#ifdef ENABLE_RS41_RX
    uint32_t   last_second = Sonde_Seconds();
#endif
#ifdef ENABLE_RS41_RELAY
    bool       ptt_was_down = true;
#endif

    while (!RS41_SerialWantsClose()) {
#ifdef ENABLE_RS41_RX
        const uint16_t flags = Sonde_Interrupts();
        if (flags & BK4819_REG_02_FSK_RX_SYNC) {
            gSondeApp.syncs++;
            Sonde_Decode(Sonde_Capture(flags));
            Sonde_Arm();
        } else if (flags & BK4819_REG_02_FSK_RX_FINISHED) {
            Sonde_Arm();
        }
#else
        SYSTEM_DelayMs(1);
#endif

        if (gGlobalSysTickCounter - last_poll >= 3u) {
            last_poll = gGlobalSysTickCounter;
#ifdef ENABLE_RS41_RX
            gSondeApp.last_rssi = BK4819_GetRSSI_dBm();
#endif

#ifdef SONDE_POLLS_SERIAL
            Sonde_PollSerial();
#endif
#ifdef ENABLE_APRS_TX
            APRS_TxCooldown();   // without this only one packet ever goes out
            Sonde_AfterAprs();
#endif

#ifdef ENABLE_RS41_RELAY
            // PTT isn't in KEY_Code_t here (KEYBOARD_Poll never returns KEY_PTT).
            // It arms and disarms the relay; it only transmits on the send page.
            const bool ptt_down = !GPIO_CheckBit(&GPIOC->DATA, GPIOC_PIN_PTT);
            if (ptt_down && !ptt_was_down && gSondeApp.mode != SONDE_MODE_SEND) {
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
#ifdef SONDE_SENDS
            if (RS41_SerialKeyed() || (gSondeApp.mode == SONDE_MODE_SEND && Sonde_PttPressed())) {
                RS41_SerialSending(true);
                Sonde_Transmit();
                RS41_SerialSending(false);
            }
#elif defined(ENABLE_RS41_TX)
            if (Sonde_PttDown()) {
                SYSTEM_DelayMs(20);
                if (Sonde_PttDown())
                    Sonde_TxTest();
            }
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

#ifdef ENABLE_RS41_RX
        if (Sonde_Seconds() != last_second) {
            last_second = Sonde_Seconds();
            Sonde_EverySecond();
        }
#endif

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

    RS41_SerialOpen(false);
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
