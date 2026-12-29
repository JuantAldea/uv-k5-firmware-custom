/* Sends numbered APRS packets for another receiver to decode (F + 9).
 *
 * A bench test for `make ENABLE_APRS_TX_TEST=1`, to find out how this radio
 * should send APRS. The packets are the item the RS41 relay sends, from a made-up
 * place, and say themselves how they were sent: "#12 TONES 66 P1" is number 12 with
 * APRS_SendTones() at level 66 and power 1, "#13 MODEM P1" the chip's own modem, as
 * the firmware sent before.
 *
 * They have no digipeater path, a frequency of their own, and power levels from far
 * below the normal ones up to the lowest of those: this is for radios side by side
 * on a table.
 *
 *     PTT       hold it: a packet now, and every 4 seconds
 *     MENU      tones or modem
 *     *         level of the tones (their deviation)
 *     side keys trim the clock that times the tones' bits, 0.5% a press
 *     UP, DOWN  power, 1 to 7
 *     0 to 9    frequency, six digits in kHz
 *     EXIT      leave
 *
 * A PC can do it too, over the programming cable: see aprs_tx_test.h.
 */

#include <string.h>

#include "aprs_tx_test.h"
#include "aprs_minimal.h"   // before driver/bk4819.h: see radiosonde.c
#include "aprs_tones.h"
#include "chFrScanner.h"
#include "uart.h"
#include "../audio.h"
#include "../bsp/dp32g030/gpio.h"
#include "../driver/backlight.h"
#include "../driver/bk4819.h"
#include "../driver/gpio.h"
#include "../driver/keyboard.h"
#include "../driver/st7565.h"
#include "../driver/system.h"
#include "../external/printf/printf.h"
#include "../frequencies.h"
#include "../functions.h"
#include "../helper/battery.h"
#include "../misc.h"
#include "../radio.h"
#include "../settings.h"
#include "../ui/helper.h"
#include "../ui/ui.h"

extern volatile uint32_t gGlobalSysTickCounter;  // scheduler.c, 10 ms

#define PACKET_EVERY_10MS 400u
#define POWER_MAX         7u
#define ENTRY_DIGITS      6u
#define TRIM_MAX          4
#define NUMBER_MAX        999u
#define LEVEL_MAX         99u              // two digits: the screen and the comment have no room for more

static const uint8_t tone_levels[] = {48, 66, 96};

// Kept until the radio is switched off
static uint32_t frequency = APRS_TX_TEST_FREQUENCY;   // 10 Hz
static uint8_t  power     = 1;
static uint8_t  low_bias;                 // the amplifier's, for the lowest normal power on this frequency
static uint8_t  level     = 66;           // of the tones
static bool     modem;
static int8_t   trim;                     // of the processor's clock, in 0.5%
static uint16_t number;                   // of the last packet, sent or refused, 1 to 999
static uint16_t late_us;                  // the most a tone change of it was late

static uint32_t entry;                    // the frequency being typed, in kHz
static uint8_t  entry_digits;
static char     status[2][19];            // what became of the last packet
static uint8_t  state;                    // the same for the PC
static bool     is_open, want_open;

// ============================================================
// Screen, 18 characters wide
// ============================================================

static void Test_TrimText(char *s)        // " +0.5%"
{
    const unsigned tenths = 5u * (unsigned)(trim < 0 ? -trim : trim);
    sprintf(s, " %c%u.%u%%", trim < 0 ? '-' : '+', tenths / 10u, tenths % 10u);
}

static void Test_Show(const char *bottom)
{
    char s[24];

    UI_DisplayClear();
    memset(gStatusLine, 0, sizeof(gStatusLine));
    UI_PrintStringSmallBufferNormal("APRS TEST", gStatusLine);

    if (entry_digits) {
        // What is typed so far, then dashes
        uint32_t left = entry;
        for (uint8_t i = ENTRY_DIGITS; i-- > 0;) {
            const uint8_t at = i + (i >= 3u);
            if (i >= entry_digits) {
                s[at] = '-';
            } else {
                s[at] = (char)('0' + left % 10u);
                left /= 10u;
            }
        }
        s[3] = '.';
        strcpy(&s[7], " MHZ");
    } else {
        sprintf(s, "%u.%03u MHZ", (unsigned)(frequency / 100000u), (unsigned)(frequency / 100u % 1000u));
    }
    UI_PrintStringSmallNormal(s, 0, 0, 0);

    if (modem)
        strcpy(s, "MODEM 1200/1800");
    else
        sprintf(s, "TONES 1200/2200 %u", level);
    UI_PrintStringSmallNormal(s, 0, 0, 1);
    sprintf(s, "POWER %u OF %u", power, POWER_MAX);
    UI_PrintStringSmallNormal(s, 0, 0, 2);
    if (!modem) {
        sprintf(s, "CLOCK %u", (unsigned)(SYSTEM_ClockHz() / 1000u));
        Test_TrimText(s + strlen(s));
        UI_PrintStringSmallNormal(s, 0, 0, 3);
    }
    UI_PrintStringSmallNormal(status[0], 0, 0, 4);
    UI_PrintStringSmallNormal(status[1], 0, 0, 5);
    UI_PrintStringSmallNormal(bottom, 0, 0, 6);

    ST7565_BlitStatusLine();
    ST7565_BlitFullScreen();
}

// ============================================================
// Transmitter
// ============================================================

static bool Test_PttDown(void)
{
    return !GPIO_CheckBit(&GPIOC->DATA, GPIOC_PIN_PTT);
}

// 1 to 3 as the RS41 sender's (radiosonde.c): 1 and 2 with the amplifier off, so only
// what leaks through is sent; 3 is the normal drive for the band with the amplifier on
// but without bias. 4 to 7 add a quarter of the bias each: 7 is the lowest normal
// power, LOW1. Measured on 402.5 MHz only, at a receiver without an antenna beside it:
// 1: -86 dBm, 2: -78, 3 and 4: -46, 5: -42, 7: -12, which was too much for it. On
// 144.9 MHz an RT-950 PRO's spectrum showed 5 and up only.
static void Test_SetPower(void)
{
    if (power >= 3u) {
        BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, true);
        BK4819_SetupPowerAmplifier((uint8_t)(low_bias * (power - 3u) / 4u), frequency);
    } else {
        BK4819_WriteRegister(BK4819_REG_36, (power == 1u) ? 0x22 : 0x3F);
    }
}

// A packet, keyed like every other transmission through RADIO_PrepareTX(), on a
// plain VFO made for it: what the main screen is set to must not matter.
static void Test_Send(void)
{
    state = APRS_TEST_REFUSED;
    if (!APRS_Configured()) {
        strcpy(status[0], "NO CALLSIGN: SET");
        strcpy(status[1], "\"Call\" IN THE MENU");
        return;
    }

    gEeprom.RX_VFO = gEeprom.TX_VFO;
    gRxVfo         = gTxVfo;
    const VFO_Info_t saved = *gTxVfo;
    RADIO_InitInfo(gTxVfo, FREQ_CHANNEL_FIRST + FREQUENCY_GetBand(frequency), frequency);
    low_bias = gTxVfo->TXP_CalculatedSetting;
    gTxVfo->TXP_CalculatedSetting = 0;    // nothing more than asked for at key-up

    BATTERY_Measure();
    gTxAmplifierLater = true;
    RADIO_PrepareTX();
    gTxAmplifierLater = false;
    if (gCurrentFunction == FUNCTION_TRANSMIT) {
        Test_SetPower();

        char comment[APRS_TEST_COMMENT_MAX + 1];
        if (modem)
            sprintf(comment, " #%u MODEM", number);
        else
            sprintf(comment, " #%u TONES %u", number, level);

        // Keying up has drawn the main screen
        sprintf(status[0], "SENT%s", comment);
        sprintf(comment + strlen(comment), " P%u", power);
        if (!modem && trim != 0)
            Test_TrimText(comment + strlen(comment));
        status[1][0] = 0;
        Test_Show("SENDING");

        const uint32_t clock = SYSTEM_ClockHz();
        late_us = APRS_SendTestPacket(comment, modem ? 0 : level, clock + (int32_t)(clock / 200u) * trim);
        state   = APRS_TEST_SENT;
        if (!modem)
            sprintf(status[1], "TIMING %s %uUS", (late_us < APRS_TONES_BIT_US / 2u) ? "OK" : "BAD", late_us);

        // Not APP_EndTransmission(): a roger beep or a tail isn't part of the test
        RADIO_SetupRegisters(false);
        FUNCTION_Select(FUNCTION_FOREGROUND);
    } else {
        // It has beeped. The reasons it has here, in its order
        strcpy(status[0], "TX REFUSED:");
        if (TX_freq_check(frequency) != 0)
            strcpy(status[1], "FREQUENCY LOCKED");
        else if (SerialConfigInProgress())
            strcpy(status[1], "PC PROGRAM BUSY");
        else if (gBatteryDisplayLevel == 0 || gBatteryDisplayLevel > 6)
            strcpy(status[1], "BATTERY");
        else
            strcpy(status[1], "NOT AN FM BAND");
    }

    *gTxVfo = saved;
    RADIO_SelectVfos();
    AUDIO_AudioPathOff();
}

// ============================================================
// The PC
// ============================================================

static bool Test_FrequencyOk(uint32_t khz)
{
    // RADIO_PrepareTX() decides what may be sent on
    return khz >= 18000u && khz <= 660000u;
}

static uint8_t Test_Order(const APRS_TestCommand_t *cmd)
{
    if (!is_open)
        return APRS_TEST_CLOSED;
    if (cmd->Number == number && state != APRS_TEST_NONE)
        return APRS_TEST_OK;              // it has missed the reply
    if (cmd->Number == 0 || cmd->Number > NUMBER_MAX || cmd->Level > LEVEL_MAX ||
        cmd->Trim < -TRIM_MAX || cmd->Trim > TRIM_MAX || cmd->Power == 0 || cmd->Power > POWER_MAX || !Test_FrequencyOk(cmd->Frequency / 100u))
        return APRS_TEST_RANGE;

    frequency = cmd->Frequency;
    modem     = cmd->Level == 0;
    if (!modem)
        level = cmd->Level;
    trim      = cmd->Trim;
    power     = cmd->Power;
    number    = cmd->Number;
    state     = APRS_TEST_WAITING;
    return APRS_TEST_OK;
}

void APRS_TestCommand(const APRS_TestCommand_t *cmd, APRS_TestReply_t *reply)
{
    memset(reply, 0, sizeof(*reply));
    if (cmd->Action == APRS_TEST_SEND) {
        reply->Result = Test_Order(cmd);
    } else if (cmd->Action == APRS_TEST_OPEN && !is_open) {
        want_open = gScreenToDisplay == DISPLAY_MAIN && gScanStateDir == SCAN_OFF && gCurrentFunction != FUNCTION_TRANSMIT;
        reply->Result = want_open ? APRS_TEST_OK : APRS_TEST_BUSY;
    }

    reply->Token     = cmd->Token;
    reply->Open      = is_open;
    reply->State     = state;
    reply->Number    = number;
    reply->LateUs    = late_us;
    reply->Frequency = frequency;
    reply->ClockHz   = SYSTEM_ClockHz();
    reply->Power     = power;
    reply->FLock     = gSetting_F_LOCK;
    reply->Level     = modem ? 0 : level;
    reply->Trim      = trim;
    if (APRS_Configured())
        memcpy(reply->Callsign, gEeprom.APRS_CALLSIGN, sizeof(reply->Callsign));
    reply->Ssid      = gEeprom.APRS_SSID;
    strcpy(reply->Text[0], status[0]);
    strcpy(reply->Text[1], status[1]);
}

bool APRS_TestWantsOpen(void)
{
    const bool wanted = want_open;
    want_open = false;
    return wanted;
}

// ============================================================
// Keys
// ============================================================

// False to leave
static bool Test_HandleKey(KEY_Code_t key)
{
    if (key <= KEY_9) {
        entry = entry_digits ? entry * 10u + key : key;
        if (++entry_digits == ENTRY_DIGITS) {
            entry_digits = 0;
            if (Test_FrequencyOk(entry))
                frequency = entry * 100u;
        }
        return true;
    }

    const bool typing = entry_digits != 0;
    entry_digits = 0;

    switch (key) {
        case KEY_EXIT:
            return typing;                // the first one only clears the entry
        case KEY_MENU:
            modem = !modem;
            break;
        case KEY_STAR: {
            uint8_t i = 0;                // the next one up; the PC's may be none of these
            while (i < ARRAY_SIZE(tone_levels) && tone_levels[i] <= level)
                i++;
            level = tone_levels[i % ARRAY_SIZE(tone_levels)];
            break;
        }
        case KEY_UP:
            if (power < POWER_MAX)
                power++;
            break;
        case KEY_DOWN:
            if (power > 1u)
                power--;
            break;
        case KEY_SIDE1:
            if (trim < TRIM_MAX)
                trim++;
            break;
        case KEY_SIDE2:
            if (trim > -TRIM_MAX)
                trim--;
            break;
        default:
            break;
    }
    return true;
}

void APP_RunAprsTxTest(void)
{
    static const char idle[] = "HOLD PTT TO SEND";
    KEY_Code_t last_key  = KEY_9;         // still down from F + 9
    uint32_t   last_sent = gGlobalSysTickCounter - PACKET_EVERY_10MS;
    bool       was_down  = false;

    entry_digits = 0;
    status[0][0] = status[1][0] = 0;
    state   = APRS_TEST_NONE;
    is_open = true;
    if (gCurrentFunction == FUNCTION_POWER_SAVE)
        FUNCTION_Select(FUNCTION_FOREGROUND);   // a key has done this; the PC hasn't
    AUDIO_AudioPathOff();
    BACKLIGHT_TurnOn();
    Test_Show(idle);

    while (true) {
        const KEY_Code_t key = KEYBOARD_Poll();
        if (key != last_key) {
            last_key = key;
            if (key != KEY_INVALID) {
                if (!Test_HandleKey(key))
                    break;
                BACKLIGHT_TurnOn();
                Test_Show(was_down ? "NEXT IN 4 S" : idle);
            }
        }

        if (UART_IsCommandAvailable())
            UART_HandleCommand();
        if (state == APRS_TEST_WAITING) {
            entry_digits = 0;
            BACKLIGHT_TurnOn();
            Test_Send();
            Test_Show(idle);
        }

        // Data on the programming cable may reach the PTT line, so it has to stay
        bool down = Test_PttDown();
        for (uint8_t i = 0; down && i < 20; i++) {
            SYSTEM_DelayMs(1);
            down = Test_PttDown();
        }

        if (down && (!was_down || gGlobalSysTickCounter - last_sent >= PACKET_EVERY_10MS)) {
            last_sent    = gGlobalSysTickCounter;
            entry_digits = 0;
            BACKLIGHT_TurnOn();
            number = number % NUMBER_MAX + 1u;
            Test_Send();
            Test_Show("NEXT IN 4 S");
        } else if (!down && was_down) {
            Test_Show(idle);
        }
        was_down = down;
        SYSTEM_DelayMs(10);
    }

    is_open = false;

    // Not to the main screen with a key still held: it would transmit
    while (Test_PttDown() || KEYBOARD_Poll() != KEY_INVALID)
        SYSTEM_DelayMs(20);
    SYSTEM_DelayMs(50);

    RADIO_SetupRegisters(true);
    ST7565_FillScreen(0);
    GUI_SelectNextDisplay(DISPLAY_MAIN);
}
