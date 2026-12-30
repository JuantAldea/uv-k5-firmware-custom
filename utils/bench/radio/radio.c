// A pretended UV-K5 for the PC. The firmware's own sources run in it: APRS, the RS41
// screen, the radio's setup and the serial commands. Pretended are the BK4819's
// registers, the clock, the keys, the screen and the cable, which is a pseudo-terminal
// that utils/aprs_pc.py, rs41_send.py and rs41_log.py talk to like to a radio.
//
//   radio LINK [seconds=60] [fly=FRAMES] [heard=PACKETS] [key=KEY@FROM-TO]...
//         [battery=VOLTS@SECOND]... [vfo=14490000] [nocall] [lock] [menu]
//
//   LINK     where the "cable" appears
//   fly      a sonde on 402.5 MHz: this file's RS41 frames, one a second
//   heard    this file's APRS packets arrive, after 2.5 s, one every 0.3 s
//   key      holds a key (driver/keyboard.h's number, 99 is PTT) from one second to another
//   battery  its voltage from that second on; 7.8 V unless told
//   nocall, lock, menu   no callsign, F Lock at its strictest, the menu is open
//
// Prints what the radio does: "APRS ..." and "RS41 ..." for what it transmits, which
// ../test_radio.py decodes, "KEYED ..." whenever the transmitter goes on, even without
// data, "LCD ..." for the screen's small text, "MEASURED ..." whenever the battery is,
// and some more.
//
// It can't show how a signal sounds or how far it gets, nor what the real modem makes
// of a weak one. Built by ../test_radio.py.

#define _GNU_SOURCE
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include "app/aprs_minimal.h"
#include "app/chFrScanner.h"
#include "app/radiosonde.h"
#ifdef ENABLE_RS41_PC
#include "app/rs41_serial.h"
#endif
#ifdef ENABLE_APRS_TX_TEST
#include "app/aprs_tx_test.h"
#endif
#include "app/uart.h"
#include "board.h"
#include "driver/keyboard.h"
#undef APRS_MAX_PACKET_SIZE              // aprs_minimal.h and bk4819.h both have it
#include "bsp/dp32g030/dma.h"
#include "bsp/dp32g030/gpio.h"
#include "driver/bk4819.h"
#include "driver/gpio.h"
#include "functions.h"
#include "helper/battery.h"
#include "misc.h"
#include "radio.h"
#include "settings.h"
#include "ui/ui.h"

#define CPU_HZ         48185000u         // the user's radio, measured: not quite 48 MHz
#define TICK           480000u           // the 10 ms interrupt, in CPU cycles
#define REGISTER_TIME  (48 * 89)         // one BK4819 register over its serial bus
#define UART_BYTE_TIME 12500u            // 38400 baud
#define PTT            99

// ---- time ----------------------------------------------------------------

volatile uint32_t gGlobalSysTickCounter = 1000;
static uint64_t   now, ticks;            // CPU cycles, interrupts

static void Cable_Poll(void);

static double Seconds(void) { return now / (double)CPU_HZ; }

static void Spend(uint64_t cycles)
{
    now += cycles;
    while (now / TICK > ticks) {
        ticks++;
        gGlobalSysTickCounter++;
        now += rand() % (48 * 40);       // the interrupt itself, up to 40 us
        Cable_Poll();
    }
}

typedef struct { uint32_t LOAD, VAL; } SysTick_Mock_t;

SysTick_Mock_t *Mock_SysTick(void)       // for app/aprs_tones.c
{
    static SysTick_Mock_t t;
    Spend(30);
    t.LOAD = TICK - 1;
    t.VAL  = TICK - 1 - now % TICK;
    return &t;
}

static void Air(void);

void SYSTEM_DelayMs(uint32_t ms)
{
    while (ms--) {
        Spend(48000);
        Air();
    }
}

void     SYSTICK_DelayUs(uint32_t us) { Spend(us * 48ull); }
uint32_t SYSTEM_ClockHz(void)         { return CPU_HZ; }

// ---- the BK4819: what it sends ---------------------------------------------

static uint16_t reg[128];

static uint32_t Tuned(void) { return reg[0x38] | (uint32_t)reg[0x39] << 16; }   // in 10 Hz
static bool Amplifier(void) { return reg[0x33] >> 5 & 1; }

// For how long the amplifier was on, each time
static void Amplifier_Write(BK4819_REGISTER_t r, uint16_t value)
{
    static double since;
    if (r != BK4819_REG_33 || (value >> 5 & 1) == Amplifier())
        return;
    if (Amplifier())
        printf("AMPLIFIER %.4f\n", Seconds() - since);
    since = Seconds();
}

// APRS: every change of tone 1, from the first until the tones are switched off
static struct { double at; uint16_t tone; } tones[4000];
static int tone_count, highest_bias;

static void Tones_Write(BK4819_REGISTER_t r, uint16_t value)
{
    if (r == BK4819_REG_36 && gCurrentFunction == FUNCTION_TRANSMIT && value >> 8 > highest_bias)
        highest_bias = value >> 8;
    if (r == BK4819_REG_71 && tone_count < 4000) {
        tones[tone_count].at = Seconds();
        tones[tone_count++].tone = value;
    }
    if (r == BK4819_REG_70 && value == 0 && tone_count) {
        printf("APRS %.4f %d %d %.7f", Tuned() / 1e5, highest_bias, Amplifier(), Seconds());
        for (int i = 0; i < tone_count; i++)
            printf(" %.7f:%u", tones[i].at, tones[i].tone);
        puts("");
        tone_count = highest_bias = 0;
    }
}

// RS41: the modem's FIFO. 340 bytes are 20 of preamble and a frame, highest bit first,
// where RS41 has the lowest first
static uint8_t sending[400];
static int     sending_count;
static bool    sent;

static uint8_t Reversed(uint8_t x)
{
    uint8_t y = 0;
    for (int i = 0; i < 8; i++)
        y = y << 1 | (x >> i & 1);
    return y;
}

static void Modem_Write(BK4819_REGISTER_t r, uint16_t value)
{
    if (gCurrentFunction == FUNCTION_TRANSMIT) {
        if (r == BK4819_REG_5F && sending_count < 399) {
            sending[sending_count++] = Reversed(value & 0xFF);
            sending[sending_count++] = Reversed(value >> 8);
            if (sending_count == 340) {
                printf("RS41 %.4f %d %d ", Tuned() / 1e5, reg[0x36] >> 8, Amplifier());
                for (int i = 20; i < 340; i++)
                    printf("%02X", sending[i]);
                puts("");
            }
        }
        if (r == BK4819_REG_58 && value == 0)
            sending_count = 0;
    }
    if (r == BK4819_REG_5F && sending_count >= 340)
        sent = true;
    if (r == BK4819_REG_02)
        sent = false;
}

void BK4819_WriteRegister(BK4819_REGISTER_t r, uint16_t value)
{
    static bool was_keyed;
    const bool  keyed = gCurrentFunction == FUNCTION_TRANSMIT;
    if (keyed && !was_keyed)
        printf("KEYED %.1f\n", Seconds());
    was_keyed = keyed;

    Spend(REGISTER_TIME + rand() % 200);
    Amplifier_Write(r, value);
    reg[r] = value;
    Modem_Write(r, value);
    Tones_Write(r, value);
}

// ---- the BK4819: what it receives --------------------------------------------

#define CAPTURE_BYTES 360
#define SONDE_AT      40250000           // in 10 Hz

static uint8_t flight[60][CAPTURE_BYTES];
static int     flight_frames, next_frame, receiving = -1, received;
static double  next_at = 1;

// What the modem hands over from the sync on: some preamble, the frame, noise
static void Fly(const char *path)
{
    static char line[700];
    FILE *f = fopen(path, "r");
    while (f && flight_frames < 60 && fgets(line, sizeof(line), f)) {
        uint8_t *c = flight[flight_frames++];
        unsigned byte;
        for (int i = 0; i < CAPTURE_BYTES; i++)
            c[i] = i < 3 ? 0x55 : rand() >> 7;
        for (int i = 0; i < 320 && sscanf(line + 2 * i, "%2x", &byte) == 1; i++)
            c[3 + i] = Reversed(byte);
    }
    if (!flight_frames) {
        fprintf(stderr, "No frames in %s\n", path);
        exit(1);
    }
    fclose(f);
}

static bool Modem_Listens(void)
{
    return reg[0x59] == 0x1000 && !Amplifier() && abs((int)Tuned() - SONDE_AT) < 300;
}

static void Air(void)
{
    if (receiving >= 0 && !Modem_Listens())
        receiving = -1;
    if (!flight_frames || Seconds() < next_at)
        return;
    if (Seconds() < next_at + 0.1 && receiving < 0 && Modem_Listens()) {
        receiving = next_frame;
        received  = -1;
    }
    while (next_at <= Seconds()) {
        next_at += 1;
        next_frame = (next_frame + 1) % flight_frames;
    }
}

uint16_t BK4819_ReadRegister(BK4819_REGISTER_t r)
{
    Spend(REGISTER_TIME);
    Air();
    if (r == BK4819_REG_0C)              // <0>: there is an interrupt
        return gCurrentFunction == FUNCTION_TRANSMIT ? sent : receiving >= 0;
    if (r == BK4819_REG_02) {            // which one
        if (receiving < 0)
            return 0;
        if (received < 0) {
            received = 0;
            return BK4819_REG_02_FSK_RX_SYNC;
        }
        Spend(48 * 13333);               // 4 words at 4800 baud
        return received >= CAPTURE_BYTES - 16 ? BK4819_REG_02_FSK_RX_FINISHED : BK4819_REG_02_FSK_FIFO_ALMOST_FULL;
    }
    if (r == BK4819_REG_5F && receiving >= 0) {
        const uint8_t *b = &flight[receiving][received];
        received += 2;
        if (received >= CAPTURE_BYTES)
            receiving = -1;
        return b[0] | b[1] << 8;
    }
    return reg[r];
}

// ---- the cable ---------------------------------------------------------------

uint8_t UART_DMA_Buffer[256];
static int             cable = -1, cable_at;
static double          runs_for = 60;
static struct timespec started;

// Takes what the PC sent, and keeps the pretended time from running ahead of the real
static void Cable_Poll(void)
{
    if (cable < 0)
        return;
    uint8_t b[64];
    int     n;
    while ((n = read(cable, b, sizeof(b))) > 0)
        for (int i = 0; i < n; i++) {
            UART_DMA_Buffer[cable_at] = b[i];
            cable_at = (cable_at + 1) % sizeof(UART_DMA_Buffer);
        }
    DMA_CH0->ST = cable_at;

    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    const double real = t.tv_sec - started.tv_sec + (t.tv_nsec - started.tv_nsec) / 1e9;
    if (Seconds() - real > 0.002)
        usleep((Seconds() - real) * 1e6);
    if (real > runs_for)
        exit(0);
}

void UART_Send(const void *data, uint32_t size)
{
    if (write(cable, data, size) < 0) {}
    Spend((uint64_t)size * UART_BYTE_TIME);
}

uint16_t CRC_Calculate(const void *data, uint16_t size)     // the chip has it in hardware
{
    const uint8_t *b = data;
    uint16_t crc = 0;
    while (size--) {
        crc ^= *b++ << 8;
        for (int i = 0; i < 8; i++)
            crc = crc & 0x8000 ? crc << 1 ^ 0x1021 : crc << 1;
    }
    return crc;
}

static void Cable_Open(const char *link)
{
    cable = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (cable < 0 || grantpt(cable) || unlockpt(cable))
        exit(1);
    const char *name = ptsname(cable);
    if (open(name, O_RDWR | O_NOCTTY) < 0)                  // stays open between programs
        exit(1);
    char command[200];
    snprintf(command, sizeof(command), "stty -F %s raw -echo", name);
    unlink(link);
    if (system(command) || symlink(name, link))
        exit(1);
    clock_gettime(CLOCK_MONOTONIC, &started);
}

// ---- keys and screen -----------------------------------------------------------

static struct { int key; double from, to; } presses[20];
static int press_count;

KEY_Code_t KEYBOARD_Poll(void)
{
    KEY_Code_t key = KEY_INVALID;
    Spend(48 * 200);
    GPIOC->DATA |= 1u << GPIOC_PIN_PTT;                     // low when pressed
    for (int i = 0; i < press_count; i++) {
        if (Seconds() < presses[i].from || Seconds() >= presses[i].to)
            continue;
        if (presses[i].key == PTT)
            GPIOC->DATA &= ~(1u << GPIOC_PIN_PTT);
        else
            key = presses[i].key;
    }
    return key;
}

static void Show(uint8_t y, const char *text)
{
    static char last[65][60];
    char *was = last[y > 64 ? 64 : y];
    if (strcmp(was, text)) {
        snprintf(was, 60, "%s", text);
        printf("LCD %.1f %s\n", Seconds(), text);
    }
}

void GUI_DisplaySmallest(const char *text, uint8_t x, uint8_t y, bool status, bool fill)
{
    if (!status)
        Show(y, text);
}

void UI_PrintStringSmallBufferNormal(const char *text, uint8_t *buffer)
{
    if (!strncmp(text, "SONDE", 5) || !strcmp(text, "LOWBAT"))   // the title, not the last seconds beside it
        Show(64, text);
}

uint8_t gFrameBuffer[7][128], gStatusLine[128];
void UI_DisplayClear(void) {}
void UI_DisplayStatus(void) {}
void UI_PrintString(const char *t, uint8_t a, uint8_t b, uint8_t line, uint8_t width) {}
void UI_PrintStringSmallNormal(const char *t, uint8_t a, uint8_t b, uint8_t line) {}
void UI_PrintStringSmallBold(const char *t, uint8_t a, uint8_t b, uint8_t line) {}
void UI_PrintStringSmallestDark(const char *t, uint8_t x, uint8_t y, bool status, bool fill) {}
void UI_DrawPixelBuffer(uint8_t (*b)[128], uint8_t x, uint8_t y, bool fill) {}
void ST7565_BlitFullScreen(void) {}
void ST7565_BlitStatusLine(void) {}
void ST7565_FillScreen(uint8_t value) {}
void ST7565_FixInterfGlitch(void) {}

// ---- the rest of the radio -------------------------------------------------------

EEPROM_Config_t   gEeprom;
const char        Version[] = "UV-K5 on a PC";
char              gDTMF_RX_live[20];
uint8_t           gDTMF_RX_live_timeout;
int8_t            gScanStateDir;
GUI_DisplayType_t gScreenToDisplay;
bool              gIsInSubMenu;
extern inline bool SerialConfigInProgress();

// The battery: its voltage from each time on
static struct { double volts, from; } battery[10] = {{7.8, 0}};
static int battery_changes = 1;

void BOARD_ADC_GetBatteryInfo(uint16_t *voltage, uint16_t *current)
{
    double volts = 0;
    for (int i = 0; i < battery_changes; i++)
        if (Seconds() >= battery[i].from)
            volts = battery[i].volts;
    Spend(2000);
    *voltage = volts / 7.6 * gBatteryCalibration[3] + 0.5;
    *current = 0;
    printf("MEASURED %.2f %s\n", Seconds(), gCurrentFunction == FUNCTION_TRANSMIT ? "sending" : receiving >= 0 ? "during a frame" : "idle");
}

static void Battery_Read(void)                               // as the main loop does, once a second
{
    BOARD_ADC_GetBatteryInfo(&gBatteryVoltages[gBatteryVoltageIndex++ % 4], &gBatteryCurrent);
    BATTERY_GetReadings(false);
}

int UI_MENU_GetCurrentMenuId() { return 0; }

void EEPROM_ReadBuffer(uint16_t address, void *data, uint8_t size)
{
    memset(data, 0x5F, size);
    if (address == 0x0E28) {                                 // the RS41 screen's frequency
        const uint32_t frequency = SONDE_AT;
        memset(data, 0, size);
        memcpy(data, &frequency, sizeof(frequency));
    }
}

void EEPROM_WriteBuffer(uint16_t address, const void *data) {}
void SETTINGS_InitEEPROM(void) {}
void SETTINGS_SaveAPRS(void) {}
void AM_fix_enable(bool on) {}
void AM_fix_init(void) {}
void AUDIO_PlayBeep(int beep) { puts("BEEP"); }              // it refuses something
void BACKLIGHT_TurnOn(void) {}
void BACKLIGHT_TurnOff(void) {}
void DTMF_Reply(void) {}
void GUI_DisplayScreen(void) {}
void GUI_SelectNextDisplay(GUI_DisplayType_t display) {}
void UART_SendText(const char *text) {}
void APP_EndTransmission(void) { RADIO_SetupRegisters(false); }
uint16_t scale_freq(const uint16_t f) { return ((uint32_t)f * 1032444u + 50000u) / 100000u; }

#ifndef ENABLE_APRS
void APRS_TxCooldown(void) {}
#endif

void Bench_Heard(const uint8_t *frame, uint16_t size);       // aprs.c

// ------------------------------------------------------------------------------

static void Setup(uint32_t frequency)
{
#ifdef ENABLE_APRS
    gEeprom.APRS_LATITUDE  = 45000000;
    gEeprom.APRS_LONGITUDE = -93000000;
#endif
    for (int i = 0; i < 2; i++) {
        VFO_Info_t *vfo = &gEeprom.VfoInfo[i];
        RADIO_InitInfo(vfo, FREQ_CHANNEL_FIRST + (i ? 5 : 2), i ? 43350000 : frequency);
        vfo->OUTPUT_POWER = OUTPUT_POWER_LOW1;
        RADIO_ConfigureSquelchAndOutputPower(vfo);
    }
    RADIO_SelectVfos();
    gRxVfoIsActive   = true;
    gCurrentFunction = FUNCTION_FOREGROUND;
    gBatteryCalibration[3] = 2000;
    gEeprom.BATTERY_TYPE   = BATTERY_TYPE_1600_MAH;
    for (int i = 0; i < 4; i++)
        Battery_Read();
    GPIOC->DATA |= 1u << GPIOC_PIN_PTT;
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    srand(1);
    if (argc < 2)
        return 1;
    // The chip's own registers: GPIO, DMA and so on
    void *const chip = (void *)0x40000000;
    if (mmap(chip, 0x100000, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0) != chip)
        return 1;

    uint32_t frequency = 14490000;
    FILE    *heard     = NULL;
    gSetting_F_LOCK    = F_LOCK_NONE;
#ifdef ENABLE_APRS
    strcpy(gEeprom.APRS_CALLSIGN, "N0TEST");
#endif
    for (int i = 2; i < argc; i++) {
        const char *a = argv[i];
        if (!strncmp(a, "seconds=", 8))
            runs_for = atof(a + 8);
        else if (!strncmp(a, "fly=", 4))
            Fly(a + 4);
        else if (!strncmp(a, "heard=", 6))
            heard = fopen(a + 6, "r");
        else if (!strncmp(a, "vfo=", 4))
            frequency = atoi(a + 4);
        else if (press_count < 20 && sscanf(a, "key=%d@%lf-%lf", &presses[press_count].key,
                                            &presses[press_count].from, &presses[press_count].to) == 3)
            press_count++;
        else if (battery_changes < 10 && sscanf(a, "battery=%lf@%lf", &battery[battery_changes].volts,
                                                &battery[battery_changes].from) == 2)
            battery_changes++;
#ifdef ENABLE_APRS
        else if (!strcmp(a, "nocall"))
            gEeprom.APRS_CALLSIGN[0] = 0;
#endif
        else if (!strcmp(a, "lock"))
            gSetting_F_LOCK = F_LOCK_ALL;
        else if (!strcmp(a, "menu"))
            gScreenToDisplay = DISPLAY_MENU;
        else {
            fprintf(stderr, "What is %s?\n", a);
            return 1;
        }
    }
    Setup(frequency);
    Cable_Open(argv[1]);
    now = ticks = 0;
    puts("READY");

    double next_packet = 2.5;
    for (int n = 1;; n++) {                                  // the main loop, much shortened
        SYSTEM_DelayMs(10);
        reg[0x38] = frequency;
        reg[0x39] = frequency >> 16;
        if (UART_IsCommandAvailable()) {
            UART_HandleCommand();
#ifdef ENABLE_RS41_PC
            if (RS41_SerialWantsOpen()) {
                puts("OPENED");
                APP_RunRadiosonde();
                printf("CLOSED %.4f %d\n", gRxVfo->pRX->Frequency / 1e5, gCurrentFunction);
            }
#endif
#ifdef ENABLE_APRS_TX_TEST
            if (APRS_TestWantsOpen())
                APP_RunAprsTxTest();
#endif
        }
        if (n % 100 == 0)
            Battery_Read();
        if (n % 50 == 0)
            APRS_TxCooldown();
        if (heard && Seconds() > next_packet) {
            char line[400];
            if (fgets(line, sizeof(line), heard)) {
                uint8_t  frame[200];
                unsigned byte, size = 0;
                while (size < sizeof(frame) && sscanf(line + 2 * size, "%2x", &byte) == 1)
                    frame[size++] = byte;
                Bench_Heard(frame, size);
            }
            next_packet = Seconds() + 0.3;
        }
    }
}
